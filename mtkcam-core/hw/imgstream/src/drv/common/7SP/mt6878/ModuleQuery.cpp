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
#define LOG_TAG "imgstream-ModuleQuery"

#include "ModuleQuery.h"
#include <ctrl_meta.h>
#include <mtk_img_metabuf.h>
#include <map>
#include <vector>

#include "ImgS-MyLogs.h"

DECLARE_LOG_VARIABLES(imgstream-ModuleQuery);
#define LOG_INF(...) IMGS_LOGK(__VA_ARGS__)
#define LOG_WRN(...) IMGS_LOGW(__VA_ARGS__)
#define LOG_ERR(...) IMGS_LOGE(__VA_ARGS__)


namespace NSCam {
namespace NSImgStream {
/******************************************************************************
 *
 ******************************************************************************/
static std::map<IMG_SYS_INFO_ENUM, MUINT32> gmapImgsysInfo = {
    {IMG_SYS_INFO_DIPVERSION, IMG_DIP_HW_VERSION_7SP},
    {IMG_SYS_INFO_FM_WIDTH_LIMITATION, 2304},
    {IMG_SYS_INFO_MIN_WIDTH_N1, 16},
    {IMG_SYS_INFO_MIN_HEIGHT_N1, 10},
    {IMG_SYS_INFO_MIN_WIDTH_N2, 40},
    {IMG_SYS_INFO_MIN_HEIGHT_N2, 24},
    {IMG_SYS_INFO_PIXEL_ALIGN, 64},
    {IMG_SYS_INFO_FUNCTION_SUPPORT, IMG_FUNCTION_SECURITY},
    {IMG_SYS_INFO_HW_REGISTER_INFO, sizeof(struct ImgHWRegInfo)},
    {IMG_SYS_INFO_WPE_SUPPORT, MTRUE},
    {IMG_SYS_INFO_WPE_TUNING, MTRUE},
    {IMG_SYS_INFO_WPE_HW, (EWPE_HW_EIS | EWPE_HW_TNR)},
    {IMG_SYS_INFO_TRAW_HW_SUPPORT, IMG_TRAW_HW_DSMAP | IMG_TRAW_HW_LTRAW_APUDC},
    {IMG_SYS_INFO_ME_HW_SUPPORT,
     IMG_ME_HW_LOW_QUALITY_MMG | IMG_ME_HW_NO_L1_BUFFER},
    {IMG_SYS_INFO_KERNEL_FENCE_SUPPORT, IMG_FUNCTION_KERNELFENCE}};

static std::map<IMG_PORT, PortCaps> gmapPortCaps = {
    /**************************************************************************
     * DIP Part
      {IMG_PORT,
      {SecType, SrcCrp, SrcCrpFloat, Transform, Resizable MinW, MaxW, MinH,
     MaxH}
     **************************************************************************/
    {IMG_PORT_IMGI,
     {IMG_SEC_DMA_TYPE_IMAGE, MFALSE, MFALSE, MFALSE, MFALSE, 0, 0, 0, 0}},
    {IMG_PORT_VIPI,
     {IMG_SEC_DMA_TYPE_IMAGE, MFALSE, MFALSE, MFALSE, MFALSE, 0, 0, 0, 0}},
    {IMG_PORT_REC_DSI,
     {IMG_SEC_DMA_TYPE_IMAGE, MFALSE, MFALSE, MFALSE, MFALSE, 0, 0, 0, 0}},
    {IMG_PORT_REC_DPI,
     {IMG_SEC_DMA_TYPE_IMAGE, MFALSE, MFALSE, MFALSE, MFALSE, 0, 0, 0, 0}},
    {IMG_PORT_REC_PREI,
     {IMG_SEC_DMA_TYPE_IMAGE, MFALSE, MFALSE, MFALSE, MFALSE, 0, 0, 0, 0}},
    {IMG_PORT_TNRSI,
     {IMG_SEC_DMA_TYPE_TUNE, MFALSE, MFALSE, MFALSE, MFALSE, 0, 0, 0, 0}},
    {IMG_PORT_TNRWI,
     {IMG_SEC_DMA_TYPE_TUNE, MFALSE, MFALSE, MFALSE, MFALSE, 0, 0, 0, 0}},
    {IMG_PORT_TNRMI,
     {IMG_SEC_DMA_TYPE_TUNE, MFALSE, MFALSE, MFALSE, MFALSE, 0, 0, 0, 0}},
    {IMG_PORT_TNRCI,
     {IMG_SEC_DMA_TYPE_TUNE, MFALSE, MFALSE, MFALSE, MFALSE, 0, 0, 0, 0}},
    {IMG_PORT_TNRLFDI,
     {IMG_SEC_DMA_TYPE_TUNE, MFALSE, MFALSE, MFALSE, MFALSE, 0, 0, 0, 0}},
    {IMG_PORT_TNRVBI,
     {IMG_SEC_DMA_TYPE_TUNE, MFALSE, MFALSE, MFALSE, MFALSE, 0, 0, 0, 0}},
    {IMG_PORT_TNRAIMI,
     {IMG_SEC_DMA_TYPE_TUNE, MFALSE, MFALSE, MFALSE, MFALSE, 0, 0, 0, 0}},
    {IMG_PORT_EECSI,
     {IMG_SEC_DMA_TYPE_TUNE, MFALSE, MFALSE, MFALSE, MFALSE, 0, 0, 0, 0}},
    {IMG_PORT_SNRCSI,
     {IMG_SEC_DMA_TYPE_TUNE, MFALSE, MFALSE, MFALSE, MFALSE, 0, 0, 0, 0}},
    {IMG_PORT_SNRAIMI,
     {IMG_SEC_DMA_TYPE_TUNE, MFALSE, MFALSE, MFALSE, MFALSE, 0, 0, 0, 0}},
    {IMG_PORT_CSMCSI,
     {IMG_SEC_DMA_TYPE_TUNE, MFALSE, MFALSE, MFALSE, MFALSE, 0, 0, 0, 0}},
    {IMG_PORT_CSMCI,
     {IMG_SEC_DMA_TYPE_TUNE, MFALSE, MFALSE, MFALSE, MFALSE, 0, 0, 0, 0}},
    {IMG_PORT_TNRSO,
     {IMG_SEC_DMA_TYPE_TUNE, MTRUE, MFALSE, MFALSE, MFALSE, 0, 0, 0, 0}},
    {IMG_PORT_TNRWO,
     {IMG_SEC_DMA_TYPE_TUNE, MTRUE, MFALSE, MFALSE, MFALSE, 0, 0, 0, 0}},
    {IMG_PORT_TNRMO,
     {IMG_SEC_DMA_TYPE_TUNE, MTRUE, MFALSE, MFALSE, MFALSE, 0, 0, 0, 0}},
    {IMG_PORT_IMG2O,
     {IMG_SEC_DMA_TYPE_IMAGE, MTRUE, MTRUE, MFALSE, MTRUE, 0, 0, 0, 0}},
    {IMG_PORT_IMG3O,
     {IMG_SEC_DMA_TYPE_IMAGE, MTRUE, MFALSE, MFALSE, MFALSE, 0, 0, 0, 0}},
    {IMG_PORT_IMG4O,
     {IMG_SEC_DMA_TYPE_IMAGE, MTRUE, MFALSE, MFALSE, MFALSE, 0, 0, 0, 0}},
    {IMG_PORT_LFEOI,
     {IMG_SEC_DMA_TYPE_TUNE, MFALSE, MFALSE, MFALSE, MFALSE, 0, 0, 0, 0}},
    {IMG_PORT_RFEOI,
     {IMG_SEC_DMA_TYPE_TUNE, MFALSE, MFALSE, MFALSE, MFALSE, 0, 0, 0, 0}},
    {IMG_PORT_FMO,
     {IMG_SEC_DMA_TYPE_TUNE, MFALSE, MFALSE, MFALSE, MFALSE, 0, 0, 0, 0}},
    {IMG_PORT_CSMCSO,
     {IMG_SEC_DMA_TYPE_TUNE, MFALSE, MFALSE, MFALSE, MFALSE, 0, 0, 0, 0}},
    {IMG_PORT_PIMGI,
     {IMG_SEC_DMA_TYPE_IMAGE, MTRUE, MTRUE, MTRUE, MTRUE, 0, 0, 0, 0}},
    {IMG_PORT_WROTO,
     {IMG_SEC_DMA_TYPE_IMAGE, MTRUE, MTRUE, MTRUE, MTRUE, 0, 0, 0, 0}},
    {IMG_PORT_WDMAO,
     {IMG_SEC_DMA_TYPE_IMAGE, MTRUE, MTRUE, MTRUE, MTRUE, 0, 0, 0, 0}},
    /**************************************************************************
     * WPE Part
      {IMG_PORT,
      {SecType, SrcCrp, SrcCrpFloat, Transform, Resizable MinW, MaxW, MinH,
     MaxH}
     **************************************************************************/
    {IMG_PORT_WPE_WPEI,
     {IMG_SEC_DMA_TYPE_IMAGE, MFALSE, MFALSE, MFALSE, MFALSE, 1, 1, 18472,
      13856}},
    {IMG_PORT_WPE_VECI,
     {IMG_SEC_DMA_TYPE_TUNE, MFALSE, MFALSE, MFALSE, MFALSE, 2, 2, 640, 480}},
    {IMG_PORT_WPE_PSP_COEFFI,
     {IMG_SEC_DMA_TYPE_TUNE, MFALSE, MFALSE, MFALSE, MFALSE, 132, 1, 132, 1}},
    {IMG_PORT_WPE_WPEO,
     {IMG_SEC_DMA_TYPE_IMAGE, MFALSE, MFALSE, MFALSE, MFALSE, 1, 1, 18472,
      13856}},
    {IMG_PORT_WPE_MSKO,
     {IMG_SEC_DMA_TYPE_TUNE, MFALSE, MFALSE, MFALSE, MFALSE, 1, 1, 18472,
      13856}},
    {IMG_PORT_WPE_TNR_WPEI,
     {IMG_SEC_DMA_TYPE_IMAGE, MFALSE, MFALSE, MFALSE, MFALSE, 1, 1, 18472,
      13856}},
    {IMG_PORT_WPE_TNR_VECI,
     {IMG_SEC_DMA_TYPE_TUNE, MFALSE, MFALSE, MFALSE, MFALSE, 2, 2, 640, 480}},
    {IMG_PORT_WPE_TNR_PSP_COEFFI,
     {IMG_SEC_DMA_TYPE_TUNE, MFALSE, MFALSE, MFALSE, MFALSE, 132, 1, 132, 1}},
    {IMG_PORT_WPE_TNR_WPEO,
     {IMG_SEC_DMA_TYPE_IMAGE, MFALSE, MFALSE, MFALSE, MFALSE, 1, 1, 18472,
      13856}},
    {IMG_PORT_WPE_TNR_MSKO,
     {IMG_SEC_DMA_TYPE_TUNE, MFALSE, MFALSE, MFALSE, MFALSE, 1, 1, 18472,
      13856}},
    // TRAW/LTRAW
    {IMG_PORT_TIMGI,
     {IMG_SEC_DMA_TYPE_TUNE_SHARED, MFALSE, MFALSE, MFALSE, MFALSE, 104, 65535,
      20, 65535}},
    {IMG_PORT_LTIMGI,
     {IMG_SEC_DMA_TYPE_TUNE_SHARED, MFALSE, MFALSE, MFALSE, MFALSE, 104, 65535,
      20, 65535}},
    {IMG_PORT_TIMGO,
     {IMG_SEC_DMA_TYPE_IMAGE, MFALSE, MFALSE, MFALSE, MFALSE, 104, 65535, 20,
      65535}},
    {IMG_PORT_TYUVO,
     {IMG_SEC_DMA_TYPE_IMAGE, MFALSE, MFALSE, MFALSE, MFALSE, 2, 65535, 6,
      65535}},
    {IMG_PORT_TYUV2O,
     {IMG_SEC_DMA_TYPE_IMAGE, MFALSE, MFALSE, MFALSE, MFALSE, 4, 65535, 2,
      65535}},
    {IMG_PORT_LTYUV2O,
     {IMG_SEC_DMA_TYPE_IMAGE, MFALSE, MFALSE, MFALSE, MFALSE, 4, 65535, 2,
      65535}},
    {IMG_PORT_TYUV3O,
     {IMG_SEC_DMA_TYPE_IMAGE, MFALSE, MFALSE, MFALSE, MFALSE, 4, 65535, 2,
      65535}},
    {IMG_PORT_LTYUV3O,
     {IMG_SEC_DMA_TYPE_IMAGE, MFALSE, MFALSE, MFALSE, MFALSE, 4, 65535, 2,
      65535}},
    {IMG_PORT_TYUV4O,
     {IMG_SEC_DMA_TYPE_IMAGE, MFALSE, MFALSE, MFALSE, MFALSE, 4, 65535, 2,
      65535}},
    {IMG_PORT_LTYUV4O,
     {IMG_SEC_DMA_TYPE_IMAGE, MFALSE, MFALSE, MFALSE, MFALSE, 4, 65535, 2,
      65535}},
    {IMG_PORT_TYUV5O,
     {IMG_SEC_DMA_TYPE_IMAGE, MFALSE, MFALSE, MFALSE, MFALSE, 32, 65535, 32,
      65535}},
};
/******************************************************************************
 *
 ******************************************************************************/
std::map<IMG_SYS_INFO_ENUM, MUINT32>* getImgsysInfo() {
  return &gmapImgsysInfo;
}

/******************************************************************************
 *
 ******************************************************************************/
std::map<IMG_PORT, PortCaps>* getPortInfo() {
  return &gmapPortCaps;
}

/******************************************************************************
 *
 ******************************************************************************/
bool isWPEport(IMG_PORT PortIdx) {
  switch (PortIdx) {
    case IMG_PORT_WPE_WPEI:
    case IMG_PORT_WPE_VECI:
    case IMG_PORT_WPE_WPEO:
    case IMG_PORT_WPE_MSKO:
    case IMG_PORT_WPE_PSP_COEFFI:
    case IMG_PORT_WPE_TNR_WPEI:
    case IMG_PORT_WPE_TNR_VECI:
    case IMG_PORT_WPE_TNR_WPEO:
    case IMG_PORT_WPE_TNR_MSKO:
    case IMG_PORT_WPE_TNR_PSP_COEFFI:
      return true;
    default:
      return false;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void getPortAlign_wpe(IMG_PORT PortIdx,
                      NSCam::EImageFormat eImgFmt,
                      MUINT32 w,
                      MUINT32 h __unused,
                      PortAlignment& portalign) {
#define W_STRIDE_ALIGN(PortIdx, bpp)          \
  ({                                          \
    uint32_t _align = 1;                      \
    if ((PortIdx == IMG_PORT_WPE_WPEI) ||     \
        (PortIdx == IMG_PORT_WPE_TNR_WPEI)) { \
      _align = ((bpp * 64) >> 3);             \
    } else {                                  \
      _align = 16;                            \
    }                                         \
    _align;                                   \
  })

  switch (PortIdx) {
    case IMG_PORT_WPE_WPEI:
    case IMG_PORT_WPE_TNR_WPEI:
    case IMG_PORT_WPE_WPEO:
    case IMG_PORT_WPE_TNR_WPEO:
      portalign.mWPixAlign = 1;
      portalign.mWPixSize = getWPixSize(w, portalign.mWPixAlign);

      if ((PortIdx == IMG_PORT_WPE_WPEO) ||
          (PortIdx == IMG_PORT_WPE_TNR_WPEO)) {
        if (IsPortFmtSupport(PortIdx, eImgFmt) == false) {
          LOG_ERR("port(%d) doesn't support fmt(0x%x)", PortIdx, eImgFmt);
          return;
        }
      }
      //
      switch (eImgFmt) {
        case eImgFmt_UYVY:
        case eImgFmt_YUY2:
        case eImgFmt_YVYU:
        case eImgFmt_VYUY:
          portalign.mStrideByteAlign[0] = W_STRIDE_ALIGN(PortIdx, 8);
          portalign.mStrideByteSize[0] = getStrideByteSize(
              (portalign.mWPixSize << 1), portalign.mStrideByteAlign[0], 8);
          break;
        case eImgFmt_NV12:
        case eImgFmt_NV21:
          portalign.mStrideByteAlign[0] = W_STRIDE_ALIGN(PortIdx, 8);
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          //
          portalign.mStrideByteAlign[1] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[1] = getStrideByteSize(
              (portalign.mWPixSize >> 1), portalign.mStrideByteAlign[1], 8);
          break;
        case eImgFmt_I420:
        case eImgFmt_YV12:
          portalign.mStrideByteAlign[0] = W_STRIDE_ALIGN(PortIdx, 8);
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          //
          portalign.mStrideByteAlign[1] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[1] = getStrideByteSize(
              (portalign.mWPixSize >> 1), portalign.mStrideByteAlign[1], 8);
          //
          portalign.mStrideByteAlign[2] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[2] = portalign.mStrideByteSize[1];
          break;
        case eImgFmt_Y8:
          portalign.mStrideByteAlign[0] = W_STRIDE_ALIGN(PortIdx, 8);
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          break;
        case eImgFmt_MTK_YUYV_Y210:
        case eImgFmt_MTK_YVYU_Y210:
        case eImgFmt_MTK_UYVY_Y210:
        case eImgFmt_MTK_VYUY_Y210:
          portalign.mWPixSize = getWPixSize(w, portalign.mWPixAlign);
          portalign.mStrideByteAlign[0] = W_STRIDE_ALIGN(PortIdx, 10);
          portalign.mStrideByteSize[0] = getStrideByteSize(
              (portalign.mWPixSize << 1), portalign.mStrideByteAlign[0], 10);
          break;
        case eImgFmt_MTK_YUV_P010:
        case eImgFmt_MTK_YVU_P010:
          portalign.mStrideByteAlign[0] = W_STRIDE_ALIGN(PortIdx, 10);
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 10);
          //
          portalign.mStrideByteAlign[1] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[1] = portalign.mStrideByteSize[0];
          break;
        case eImgFmt_MTK_YUV_P010_3PLANE:
          portalign.mStrideByteAlign[0] = W_STRIDE_ALIGN(PortIdx, 10);
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 10);
          //
          portalign.mStrideByteAlign[1] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[1] = getStrideByteSize(
              (portalign.mWPixSize >> 1), portalign.mStrideByteAlign[1], 10);
          //
          portalign.mStrideByteAlign[2] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[2] = portalign.mStrideByteSize[1];
          break;
        case eImgFmt_YUYV_Y210:
        case eImgFmt_YVYU_Y210:
        case eImgFmt_UYVY_Y210:
        case eImgFmt_VYUY_Y210:
          portalign.mStrideByteAlign[0] = W_STRIDE_ALIGN(PortIdx, 16);
          portalign.mStrideByteSize[0] = getWPixSize(
              (portalign.mWPixSize << 2), portalign.mStrideByteAlign[0]);
          break;
        case eImgFmt_YUV_P010:
        case eImgFmt_YVU_P010:
          portalign.mStrideByteAlign[0] = W_STRIDE_ALIGN(PortIdx, 16);
          portalign.mStrideByteSize[0] = getWPixSize(
              (portalign.mWPixSize << 1), portalign.mStrideByteAlign[0]);
          //
          portalign.mStrideByteAlign[1] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[1] = portalign.mStrideByteSize[0];
          break;
        case eImgFmt_YUV_P010_3PLANE:
          portalign.mStrideByteAlign[0] = W_STRIDE_ALIGN(PortIdx, 16);
          portalign.mStrideByteSize[0] = getWPixSize(
              (portalign.mWPixSize << 1), portalign.mStrideByteAlign[0]);
          //
          portalign.mStrideByteAlign[1] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[1] =
              getWPixSize(portalign.mWPixSize, portalign.mStrideByteAlign[1]);
          //
          portalign.mStrideByteAlign[2] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[2] = portalign.mStrideByteSize[1];
          break;
        case eImgFmt_MTK_YUV_P012:
        case eImgFmt_MTK_YVU_P012:
          portalign.mStrideByteAlign[0] = W_STRIDE_ALIGN(PortIdx, 12);
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 12);
          //
          portalign.mStrideByteAlign[1] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[1] = portalign.mStrideByteSize[0];
          break;
        case eImgFmt_YUV_P012:
        case eImgFmt_YVU_P012:
          portalign.mStrideByteAlign[0] = W_STRIDE_ALIGN(PortIdx, 16);
          portalign.mStrideByteSize[0] = getWPixSize(
              (portalign.mWPixSize << 1), portalign.mStrideByteAlign[0]);
          //
          portalign.mStrideByteAlign[1] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[1] = portalign.mStrideByteSize[0];
          break;
        case eImgFmt_BAYER8:
          portalign.mStrideByteAlign[0] = W_STRIDE_ALIGN(PortIdx, 8);
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          break;
        case eImgFmt_BAYER10:
          portalign.mStrideByteAlign[0] = W_STRIDE_ALIGN(PortIdx, 10);
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 10);
          break;
        case eImgFmt_BAYER12:
          portalign.mStrideByteAlign[0] = W_STRIDE_ALIGN(PortIdx, 12);
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 12);
          break;
        case eImgFmt_BAYER8_UNPAK:
          portalign.mStrideByteAlign[0] = W_STRIDE_ALIGN(PortIdx, 16);
          portalign.mStrideByteSize[0] = getWPixSize(
              portalign.mWPixSize * 2, portalign.mStrideByteAlign[0]);
          break;
        case eImgFmt_BAYER10_UNPAK:
          portalign.mStrideByteAlign[0] = W_STRIDE_ALIGN(PortIdx, 16);
          portalign.mStrideByteSize[0] = getWPixSize(
              portalign.mWPixSize * 2, portalign.mStrideByteAlign[0]);
          break;
        case eImgFmt_BAYER12_UNPAK:
          portalign.mStrideByteAlign[0] = W_STRIDE_ALIGN(PortIdx, 16);
          portalign.mStrideByteSize[0] = getWPixSize(
              portalign.mWPixSize * 2, portalign.mStrideByteAlign[0]);
          break;
        case eImgFmt_FG_BAYER8_PAK_2PLANE:
          portalign.mStrideByteAlign[0] = W_STRIDE_ALIGN(PortIdx, 8);
          portalign.mStrideByteSize[0] = getStrideByteSize(
             portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          //
          portalign.mStrideByteAlign[1] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[1] = getStrideByteSize(
             (portalign.mWPixSize >> 1), portalign.mStrideByteAlign[1], 8);
          break;
        case eImgFmt_FG_BAYER10_PAK_2PLANE:
          portalign.mStrideByteAlign[0] = W_STRIDE_ALIGN(PortIdx, 10);
          portalign.mStrideByteSize[0] = getStrideByteSize(
             portalign.mWPixSize, portalign.mStrideByteAlign[0], 10);
          //
          portalign.mStrideByteAlign[1] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[1] = getStrideByteSize(
             (portalign.mWPixSize >> 1), portalign.mStrideByteAlign[1], 10);
          break;
        case eImgFmt_FG_BAYER12_PAK_2PLANE:
          portalign.mStrideByteAlign[0] = W_STRIDE_ALIGN(PortIdx, 12);
          portalign.mStrideByteSize[0] = getStrideByteSize(
             portalign.mWPixSize, portalign.mStrideByteAlign[0], 12);
          //
          portalign.mStrideByteAlign[1] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[1] = getStrideByteSize(
             (portalign.mWPixSize>>1), portalign.mStrideByteAlign[1], 12);
          break;
        case eImgFmt_RGB8_PAK_3PLANE:
          portalign.mStrideByteAlign[0] = W_STRIDE_ALIGN(PortIdx, 8);
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          //
          portalign.mStrideByteAlign[1] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[1] = portalign.mStrideByteSize[0];
          //
          portalign.mStrideByteAlign[2] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[2] = portalign.mStrideByteSize[0];
          break;
        case eImgFmt_RGB10_PAK_3PLANE:
          portalign.mStrideByteAlign[0] = W_STRIDE_ALIGN(PortIdx, 10);
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 10);
          //
          portalign.mStrideByteAlign[1] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[1] = portalign.mStrideByteSize[0];
          //
          portalign.mStrideByteAlign[2] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[2] = portalign.mStrideByteSize[0];
          break;
        case eImgFmt_RGB12_PAK_3PLANE:
          portalign.mStrideByteAlign[0] = W_STRIDE_ALIGN(PortIdx, 12);
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 12);
          //
          portalign.mStrideByteAlign[1] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[1] = portalign.mStrideByteSize[0];
          //
          portalign.mStrideByteAlign[2] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[2] = portalign.mStrideByteSize[0];
          break;
        case eImgFmt_RGB8_UNPAK_3PLANE:
          portalign.mStrideByteAlign[0] = W_STRIDE_ALIGN(PortIdx, 16);
          portalign.mStrideByteSize[0] = getWPixSize(
              portalign.mWPixSize * 2, portalign.mStrideByteAlign[0]);
          //
          portalign.mStrideByteAlign[1] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[1] = portalign.mStrideByteSize[0];
          //
          portalign.mStrideByteAlign[2] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[2] = portalign.mStrideByteSize[0];
          break;
        case eImgFmt_RGB10_UNPAK_3PLANE:
          portalign.mStrideByteAlign[0] = W_STRIDE_ALIGN(PortIdx, 16);
          portalign.mStrideByteSize[0] = getWPixSize(
              portalign.mWPixSize * 2, portalign.mStrideByteAlign[0]);
          //
          portalign.mStrideByteAlign[1] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[1] = portalign.mStrideByteSize[0];
          //
          portalign.mStrideByteAlign[2] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[2] = portalign.mStrideByteSize[0];
          break;
        case eImgFmt_RGB12_UNPAK_3PLANE:
          portalign.mStrideByteAlign[0] = W_STRIDE_ALIGN(PortIdx, 16);
          portalign.mStrideByteSize[0] = getWPixSize(
              portalign.mWPixSize * 2, portalign.mStrideByteAlign[0]);
          //
          portalign.mStrideByteAlign[1] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[1] = portalign.mStrideByteSize[0];
          //
          portalign.mStrideByteAlign[2] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[2] = portalign.mStrideByteSize[0];
          break;
        default:
          LOG_ERR("port(%d) doesn't support fmt(0x%x)", PortIdx, eImgFmt);
          break;
      }
      //
      break;
    case IMG_PORT_WPE_VECI:
    case IMG_PORT_WPE_TNR_VECI:
      switch (eImgFmt) {
        // 1st plane for x, 2nd plane for ym packed in 32-bit
        case eImgFmt_WARP_2PLANE:
          portalign.mWPixAlign = 1;
          portalign.mWPixSize = getWPixSize(w, portalign.mWPixAlign);
          portalign.mStrideByteAlign[0] = 16;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 32);
          //
          portalign.mStrideByteAlign[1] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[1] = portalign.mStrideByteSize[0];
          break;
        default:
          LOG_ERR("port(%d) doesn't support fmt(0x%x)", PortIdx, eImgFmt);
          break;
      }
      break;
    case IMG_PORT_WPE_PSP_COEFFI:
    case IMG_PORT_WPE_TNR_PSP_COEFFI:
      switch (eImgFmt) {
        // 2 coef. pack in 32-bit, 66 coef., buf size = mStrideByteSize*1
        case eImgFmt_STA_4BYTE:
          portalign.mWPixAlign = 1;
          portalign.mWPixSize = 132;
          portalign.mStrideByteAlign[0] = 132;
          portalign.mStrideByteSize[0] = 132;  // 33 register * 4-byte
          //
          portalign.mStrideByteAlign[1] = portalign.mStrideByteAlign[0];
          portalign.mStrideByteSize[1] = portalign.mStrideByteSize[0];
          break;
        default:
          LOG_ERR("port(%d) doesn't support fmt(0x%x)", PortIdx, eImgFmt);
          break;
      }
      break;
    case IMG_PORT_WPE_MSKO:
    case IMG_PORT_WPE_TNR_MSKO:
      switch (eImgFmt) {
        // msko width (pixel) is same to WPEO, bpp = 8
        case eImgFmt_STA_BYTE:
          portalign.mWPixAlign = 1;
          portalign.mWPixSize = getWPixSize(w, portalign.mWPixAlign);
          portalign.mStrideByteAlign[0] = 16;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          break;
        default:
          LOG_ERR("port(%d) doesn't support fmt(0x%x)", PortIdx, eImgFmt);
          break;
      }
      break;
    default:
      break;
  }
}

unsigned char getPortAlign_traw(IMG_PORT PortIdx,
                                NSCam::EImageFormat eImgFmt,
                                MUINT32 w,
                                MUINT32 h,
                                PortAlignment& portalign) {
  unsigned char FoundPort = 1;

  // TRAW/LTRAW
  switch (PortIdx) {
    case IMG_PORT_TIMGI:
    case IMG_PORT_LTIMGI:
      portalign.mStrideByteAlign[0] = 4;
      portalign.mPlaneCnt = 1;
      portalign.mWPixAlign = 1;
      portalign.mHPixAlign = 1;
      portalign.mWPixSize = getWPixSize(w, portalign.mWPixAlign);
      portalign.mHPixSize = getWPixSize(h, portalign.mHPixAlign);
      switch (eImgFmt) {
        case eImgFmt_BAYER8:
        case eImgFmt_STA_BYTE:
        case eImgFmt_Y8:
        case eImgFmt_YUY2:
        case eImgFmt_YVYU:
        case eImgFmt_UYVY:
        case eImgFmt_VYUY:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          break;
        case eImgFmt_NV12:
        case eImgFmt_NV21:
        case eImgFmt_NV16:
        case eImgFmt_NV61:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          portalign.mStrideByteSize[1] = portalign.mStrideByteSize[0];
          portalign.mPlaneCnt = 2;
          break;
        case eImgFmt_I420:
        case eImgFmt_YV12:
        case eImgFmt_I422:
        case eImgFmt_YV16:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          portalign.mPlaneCnt = 3;
          portalign.mStrideByteSize[1] = getStrideByteSize(
              portalign.mWPixSize / 2, portalign.mStrideByteAlign[0], 8);
          portalign.mStrideByteSize[2] = portalign.mStrideByteSize[1];
          break;
        case eImgFmt_RGB8_PAK_3PLANE:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          portalign.mPlaneCnt = 3;
          portalign.mStrideByteSize[1] = portalign.mStrideByteSize[0];
          portalign.mStrideByteSize[2] = portalign.mStrideByteSize[0];
          break;
        case eImgFmt_BAYER10:
        case eImgFmt_MTK_YUYV_Y210:
        case eImgFmt_MTK_YVYU_Y210:
        case eImgFmt_MTK_UYVY_Y210:
        case eImgFmt_MTK_VYUY_Y210:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 10);
          break;
        case eImgFmt_MTK_YUV_P210:
        case eImgFmt_MTK_YVU_P210:
        case eImgFmt_MTK_YUV_P010:
        case eImgFmt_MTK_YVU_P010:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 10);
          portalign.mPlaneCnt = 2;
          portalign.mStrideByteSize[1] = portalign.mStrideByteSize[0];
          break;
        case eImgFmt_MTK_YUV_P012:
        case eImgFmt_MTK_YVU_P012:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 12);
          portalign.mPlaneCnt = 2;
          portalign.mStrideByteSize[1] = portalign.mStrideByteSize[0];
          break;
        case eImgFmt_MTK_YUV_P210_3PLANE:
        case eImgFmt_MTK_YUV_P010_3PLANE:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 10);
          portalign.mPlaneCnt = 3;
          portalign.mStrideByteSize[1] = getStrideByteSize(
              portalign.mWPixSize / 2, portalign.mStrideByteAlign[0], 10);
          portalign.mStrideByteSize[2] = portalign.mStrideByteSize[1];
          break;
        case eImgFmt_RGB10_PAK_3PLANE:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 10);
          portalign.mPlaneCnt = 3;
          portalign.mStrideByteSize[1] = portalign.mStrideByteSize[0];
          portalign.mStrideByteSize[2] = portalign.mStrideByteSize[0];
          break;
        case eImgFmt_BAYER12:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 12);
          break;
        case eImgFmt_RGB12_PAK_3PLANE:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 12);
          portalign.mPlaneCnt = 3;
          portalign.mStrideByteSize[1] = portalign.mStrideByteSize[0];
          portalign.mStrideByteSize[2] = portalign.mStrideByteSize[0];
          break;
        case eImgFmt_RGB565:
          portalign.mStrideByteAlign[0] = 2;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 16);
          break;
        case eImgFmt_RGB888:
          portalign.mStrideByteAlign[0] = 3;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 24);
          break;
        case eImgFmt_FG_BAYER8_PAK_3PLANE:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          portalign.mPlaneCnt = 3;
          portalign.mStrideByteSize[1] = getStrideByteSize(
              portalign.mWPixSize / 2, portalign.mStrideByteAlign[0], 8);
          portalign.mStrideByteSize[2] = portalign.mStrideByteSize[1];
          break;
        case eImgFmt_FG_BAYER10_PAK_3PLANE:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 10);
          portalign.mPlaneCnt = 3;
          portalign.mStrideByteSize[1] = getStrideByteSize(
              portalign.mWPixSize / 2, portalign.mStrideByteAlign[0], 10);
          portalign.mStrideByteSize[2] = portalign.mStrideByteSize[1];
          break;
        case eImgFmt_FG_BAYER12_PAK_3PLANE:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 12);
          portalign.mPlaneCnt = 3;
          portalign.mStrideByteSize[1] = getStrideByteSize(
              portalign.mWPixSize / 2, portalign.mStrideByteAlign[0], 12);
          portalign.mStrideByteSize[2] = portalign.mStrideByteSize[1];
          break;
        default:
          FoundPort = 0;
          LOG_ERR("port(%d) No this fmt(0x%x)", PortIdx, eImgFmt);
          break;
      }
      break;
    case IMG_PORT_TIMGO:
      portalign.mStrideByteAlign[0] = 4;
      portalign.mPlaneCnt = 1;
      portalign.mWPixAlign = 1;
      portalign.mHPixAlign = 1;
      portalign.mWPixSize = getWPixSize(w, portalign.mWPixAlign);
      portalign.mHPixSize = getWPixSize(h, portalign.mHPixAlign);
      switch (eImgFmt) {
        case eImgFmt_BAYER8:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          break;
        case eImgFmt_BAYER10:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 10);
          break;
        case eImgFmt_BAYER12:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 12);
          break;
        case eImgFmt_RGB48:
          portalign.mStrideByteAlign[0] = 6;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 16);
          break;
        default:
          FoundPort = 0;
          LOG_ERR("port(%d) No this fmt(0x%x)", PortIdx, eImgFmt);
          break;
      }
      break;
    case IMG_PORT_TYUVO:
      portalign.mStrideByteAlign[0] = 4;
      portalign.mPlaneCnt = 1;
      portalign.mWPixAlign = 1;
      portalign.mHPixAlign = 1;
      portalign.mWPixSize = getWPixSize(w, portalign.mWPixAlign);
      portalign.mHPixSize = getWPixSize(h, portalign.mHPixAlign);
      switch (eImgFmt) {
        case eImgFmt_STA_BYTE:
        case eImgFmt_Y8:
        case eImgFmt_YUY2:
        case eImgFmt_YVYU:
        case eImgFmt_UYVY:
        case eImgFmt_VYUY:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          break;
        case eImgFmt_NV12:
        case eImgFmt_NV21:
        case eImgFmt_NV16:
        case eImgFmt_NV61:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          portalign.mStrideByteSize[1] = portalign.mStrideByteSize[0];
          portalign.mPlaneCnt = 2;
          break;
        case eImgFmt_I420:
        case eImgFmt_YV12:
        case eImgFmt_I422:
        case eImgFmt_YV16:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          portalign.mPlaneCnt = 3;
          portalign.mStrideByteSize[1] = getStrideByteSize(
              portalign.mWPixSize / 2, portalign.mStrideByteAlign[0], 8);
          portalign.mStrideByteSize[2] = portalign.mStrideByteSize[1];
          break;
        case eImgFmt_RGB8_PAK_3PLANE:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          portalign.mPlaneCnt = 3;
          portalign.mStrideByteSize[1] = portalign.mStrideByteSize[0];
          portalign.mStrideByteSize[2] = portalign.mStrideByteSize[0];
          break;
        case eImgFmt_MTK_YUYV_Y210:
        case eImgFmt_MTK_YVYU_Y210:
        case eImgFmt_MTK_UYVY_Y210:
        case eImgFmt_MTK_VYUY_Y210:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 10);
          break;
        case eImgFmt_MTK_YUV_P210:
        case eImgFmt_MTK_YVU_P210:
        case eImgFmt_MTK_YUV_P010:
        case eImgFmt_MTK_YVU_P010:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 10);
          portalign.mPlaneCnt = 2;
          portalign.mStrideByteSize[1] = portalign.mStrideByteSize[0];
          break;
        case eImgFmt_MTK_YUV_P012:
        case eImgFmt_MTK_YVU_P012:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 12);
          portalign.mPlaneCnt = 2;
          portalign.mStrideByteSize[1] = portalign.mStrideByteSize[0];
          break;
        case eImgFmt_MTK_YUV_P210_3PLANE:
        case eImgFmt_MTK_YUV_P010_3PLANE:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 10);
          portalign.mPlaneCnt = 3;
          portalign.mStrideByteSize[1] = getStrideByteSize(
              portalign.mWPixSize / 2, portalign.mStrideByteAlign[0], 10);
          portalign.mStrideByteSize[2] = portalign.mStrideByteSize[1];
          break;
        case eImgFmt_RGB10_PAK_3PLANE:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 10);
          portalign.mPlaneCnt = 3;
          portalign.mStrideByteSize[1] = portalign.mStrideByteSize[0];
          portalign.mStrideByteSize[2] = portalign.mStrideByteSize[0];
          break;
        case eImgFmt_RGB12_PAK_3PLANE:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 12);
          portalign.mPlaneCnt = 3;
          portalign.mStrideByteSize[1] = portalign.mStrideByteSize[0];
          portalign.mStrideByteSize[2] = portalign.mStrideByteSize[0];
          break;
        case eImgFmt_FG_BAYER8_PAK_3PLANE:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          portalign.mPlaneCnt = 3;
          portalign.mStrideByteSize[1] = getStrideByteSize(
              portalign.mWPixSize / 2, portalign.mStrideByteAlign[0], 8);
          portalign.mStrideByteSize[2] = portalign.mStrideByteSize[1];
          break;
        case eImgFmt_FG_BAYER10_PAK_3PLANE:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 10);
          portalign.mPlaneCnt = 3;
          portalign.mStrideByteSize[1] = getStrideByteSize(
              portalign.mWPixSize / 2, portalign.mStrideByteAlign[0], 10);
          portalign.mStrideByteSize[2] = portalign.mStrideByteSize[1];
          break;
        case eImgFmt_FG_BAYER12_PAK_3PLANE:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 12);
          portalign.mPlaneCnt = 3;
          portalign.mStrideByteSize[1] = getStrideByteSize(
              portalign.mWPixSize / 2, portalign.mStrideByteAlign[0], 12);
          portalign.mStrideByteSize[2] = portalign.mStrideByteSize[1];
          break;
        default:
          FoundPort = 0;
          LOG_ERR("port(%d) No this fmt(0x%x)", PortIdx, eImgFmt);
          break;
      }
      break;
    case IMG_PORT_TYUV2O:
    case IMG_PORT_TYUV3O:
    case IMG_PORT_TYUV4O:
    case IMG_PORT_LTYUV2O:
    case IMG_PORT_LTYUV3O:
    case IMG_PORT_LTYUV4O:
      portalign.mStrideByteAlign[0] = 4;
      portalign.mPlaneCnt = 1;
      portalign.mWPixAlign = 1;
      portalign.mHPixAlign = 1;
      portalign.mWPixSize = getWPixSize(w, portalign.mWPixAlign);
      portalign.mHPixSize = getWPixSize(h, portalign.mHPixAlign);
      switch (eImgFmt) {
        case eImgFmt_STA_BYTE:
        case eImgFmt_Y8:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          break;
        case eImgFmt_NV12:
        case eImgFmt_NV21:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          portalign.mStrideByteSize[1] = portalign.mStrideByteSize[0];
          portalign.mPlaneCnt = 2;
          break;
        case eImgFmt_MTK_YUV_P010:
        case eImgFmt_MTK_YVU_P010:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 10);
          portalign.mPlaneCnt = 2;
          portalign.mStrideByteSize[1] = portalign.mStrideByteSize[0];
          break;
        case eImgFmt_MTK_YUV_P012:
        case eImgFmt_MTK_YVU_P012:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 12);
          portalign.mPlaneCnt = 2;
          portalign.mStrideByteSize[1] = portalign.mStrideByteSize[0];
          break;
        default:
          FoundPort = 0;
          LOG_ERR("port(%d) No this fmt(0x%x)", PortIdx, eImgFmt);
          break;
      }
      break;
    case IMG_PORT_TYUV5O:
    case IMG_PORT_LTYUV5O:
      portalign.mStrideByteAlign[0] = 4;
      portalign.mPlaneCnt = 1;
      portalign.mWPixAlign = 1;
      portalign.mHPixAlign = 1;
      portalign.mWPixSize = getWPixSize(w, portalign.mWPixAlign);
      portalign.mHPixSize = getWPixSize(h, portalign.mHPixAlign);
      switch (eImgFmt) {
        case eImgFmt_STA_BYTE:
        case eImgFmt_Y8:
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          break;
        default:
          FoundPort = 0;
          LOG_ERR("port(%d) No this fmt(0x%x)", PortIdx, eImgFmt);
          break;
      }
      break;
    default:
      FoundPort = 0;
      LOG_ERR("No this port(%d)", PortIdx);
      break;
  }
  return FoundPort;
}

/******************************************************************************
 *
 ******************************************************************************/
PortAlignment getPortAlign(IMG_PORT PortIdx,
                           NSCam::EImageFormat eImgFmt,
                           MUINT32 w,
                           MUINT32 h) {
  PortAlignment portalign;

  if (isWPEport(PortIdx)) {
    getPortAlign_wpe(PortIdx, eImgFmt, w, h, portalign);
    goto port_e;
  }

  if (getPortAlign_traw(PortIdx, eImgFmt, w, h, portalign) == 1)
    goto port_e;

  switch (PortIdx) {
    // DIP
    case IMG_PORT_IMGI:
    case IMG_PORT_VIPI:
    case IMG_PORT_IMG3O:
      // YWtodo YUFD?
      portalign.mWPixAlign = 1;
      portalign.mHPixAlign = 1;
      portalign.mWPixSize = w;
      portalign.mHPixSize = h;
      switch (eImgFmt) {
        case eImgFmt_YUY2:
        case eImgFmt_YVYU:
        case eImgFmt_UYVY:
        case eImgFmt_VYUY:
          portalign.mStrideByteAlign[0] = 4;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize * 2, portalign.mStrideByteAlign[0], 8);
          break;
        case eImgFmt_NV12:
        case eImgFmt_NV21:
        case eImgFmt_NV16:
        case eImgFmt_NV61:
        case eImgFmt_I420:
        case eImgFmt_YV12:
        case eImgFmt_I422:
        case eImgFmt_YV16:
        case eImgFmt_Y8:
          portalign.mStrideByteAlign[0] = 4;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          break;
        case eImgFmt_MTK_YUYV_Y210:
        case eImgFmt_MTK_YVYU_Y210:
        case eImgFmt_MTK_UYVY_Y210:
        case eImgFmt_MTK_VYUY_Y210:
          portalign.mStrideByteAlign[0] = 4;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize * 2, portalign.mStrideByteAlign[0], 10);
          break;
        case eImgFmt_MTK_YUV_P210:
        case eImgFmt_MTK_YVU_P210:
        case eImgFmt_MTK_YUV_P210_3PLANE:
        case eImgFmt_MTK_YUV_P010:
        case eImgFmt_MTK_YVU_P010:
        case eImgFmt_MTK_YUV_P010_3PLANE:
          portalign.mStrideByteAlign[0] = 4;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 10);
          break;
        case eImgFmt_MTK_YUV_P012:
        case eImgFmt_MTK_YVU_P012:
          portalign.mStrideByteAlign[0] = 4;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 12);
          break;
        case eImgFmt_YUYV_Y210:
        case eImgFmt_YVYU_Y210:
        case eImgFmt_UYVY_Y210:
        case eImgFmt_VYUY_Y210:
          portalign.mStrideByteAlign[0] = 4;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize * 2, portalign.mStrideByteAlign[0], 16);
          break;
        case eImgFmt_YUV_P210:
        case eImgFmt_YVU_P210:
        case eImgFmt_YUV_P210_3PLANE:
        case eImgFmt_YUV_P010:
        case eImgFmt_YVU_P010:
        case eImgFmt_YUV_P010_3PLANE:
        case eImgFmt_YUV_P012:
        case eImgFmt_YVU_P012:
          portalign.mStrideByteAlign[0] = 4;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 16);
          break;
        default:
          LOG_ERR("port(%d) No this fmt(0x%x)", PortIdx, eImgFmt);
          break;
      }
      break;
    case IMG_PORT_IMG2O:
      portalign.mWPixAlign = 1;
      portalign.mHPixAlign = 1;
      portalign.mWPixSize = w;
      portalign.mHPixSize = h;
      switch (eImgFmt) {
        case eImgFmt_NV12:
        case eImgFmt_NV21:
        case eImgFmt_Y8:
          portalign.mStrideByteAlign[0] = 1;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          break;
        case eImgFmt_MTK_YUV_P010:
        case eImgFmt_MTK_YVU_P010:
          portalign.mStrideByteAlign[0] = 1;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 10);
          break;
        case eImgFmt_MTK_YUV_P012:
        case eImgFmt_MTK_YVU_P012:
          portalign.mStrideByteAlign[0] = 1;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 12);
          break;
        case eImgFmt_YUV_P010:
        case eImgFmt_YVU_P010:
        case eImgFmt_YUV_P012:
        case eImgFmt_YVU_P012:
          portalign.mStrideByteAlign[0] = 1;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 16);
          break;
        default:
          LOG_ERR("port(%d) No this fmt(0x%x)", PortIdx, eImgFmt);
          break;
      }
      break;
    case IMG_PORT_IMG4O:
      portalign.mWPixAlign = 1;
      portalign.mHPixAlign = 1;
      portalign.mWPixSize = w;
      portalign.mHPixSize = h;
      switch (eImgFmt) {
        case eImgFmt_NV12:
        case eImgFmt_NV21:
        case eImgFmt_Y8:
          portalign.mStrideByteAlign[0] = 4;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          break;
        case eImgFmt_MTK_YUV_P010:
        case eImgFmt_MTK_YVU_P010:
          portalign.mStrideByteAlign[0] = 4;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 10);
          break;
        case eImgFmt_MTK_YUV_P012:
        case eImgFmt_MTK_YVU_P012:
          portalign.mStrideByteAlign[0] = 4;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 12);
          break;
        case eImgFmt_YUV_P010:
        case eImgFmt_YVU_P010:
        case eImgFmt_YUV_P012:
        case eImgFmt_YVU_P012:
          portalign.mStrideByteAlign[0] = 4;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 16);
          break;
        default:
          LOG_ERR("port(%d) No this fmt(0x%x)", PortIdx, eImgFmt);
          break;
      }
      break;
    case IMG_PORT_REC_DSI:
    case IMG_PORT_REC_DPI:
    case IMG_PORT_REC_PREI:
      portalign.mWPixAlign = 1;
      portalign.mHPixAlign = 1;
      portalign.mWPixSize = w;
      portalign.mHPixSize = h;
      switch (eImgFmt) {
        case eImgFmt_NV12:
        case eImgFmt_NV21:
          portalign.mStrideByteAlign[0] = 1;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          break;
        case eImgFmt_MTK_YUV_P010:
        case eImgFmt_MTK_YVU_P010:
          portalign.mStrideByteAlign[0] = 1;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 10);
          break;
        case eImgFmt_MTK_YUV_P012:
        case eImgFmt_MTK_YVU_P012:
          portalign.mStrideByteAlign[0] = 1;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 12);
          break;
        case eImgFmt_YUV_P010:
        case eImgFmt_YVU_P010:
        case eImgFmt_YUV_P012:
        case eImgFmt_YVU_P012:
          portalign.mStrideByteAlign[0] = 1;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 16);
          break;
        default:
          LOG_ERR("port(%d) No this fmt(0x%x)", PortIdx, eImgFmt);
          break;
      }
      break;
    case IMG_PORT_TNRWI:
    case IMG_PORT_TNRMI:
    case IMG_PORT_TNRCI:
    case IMG_PORT_TNRLFDI:
    case IMG_PORT_TNRVBI:
    case IMG_PORT_TNRWO:
    case IMG_PORT_TNRMO:
    case IMG_PORT_CNR_BLURMAPI:
    case IMG_PORT_TNRAIMI:
    case IMG_PORT_EECSI:
    case IMG_PORT_SNRCSI:
    case IMG_PORT_SNRAIMI:
    case IMG_PORT_CSMCSI:
      portalign.mWPixAlign = 1;
      portalign.mHPixAlign = 1;
      portalign.mWPixSize = w;
      portalign.mHPixSize = h;
      portalign.mStrideByteAlign[0] = 1;
      portalign.mStrideByteSize[0] = getStrideByteSize(
          portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
      break;
    case IMG_PORT_CSMCI:
      portalign.mWPixAlign = 1;
      portalign.mHPixAlign = 1;
      portalign.mWPixSize = w;
      portalign.mHPixSize = h;
      portalign.mStrideByteAlign[0] = 1;
      portalign.mStrideByteSize[0] = getStrideByteSize(
          portalign.mWPixSize, portalign.mStrideByteAlign[0], 24);
      break;
    case IMG_PORT_LFEOI:
    case IMG_PORT_RFEOI:
      portalign.mWPixAlign = 1;
      portalign.mHPixAlign = 1;
      portalign.mWPixSize = w;
      portalign.mHPixSize = h;
      portalign.mStrideByteAlign[0] = 8;
      portalign.mStrideByteSize[0] = getStrideByteSize(
          portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
      break;
    case IMG_PORT_FMO:
      portalign.mWPixAlign = 1;
      portalign.mHPixAlign = 1;
      portalign.mWPixSize = w;
      portalign.mHPixSize = h;
      portalign.mStrideByteAlign[0] = 2;
      portalign.mStrideByteSize[0] = getStrideByteSize(
          portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
      break;
    case IMG_PORT_TNRSI:
    case IMG_PORT_TNRSO:
    case IMG_PORT_CSMCSO:
      portalign.mWPixAlign = 1;
      portalign.mHPixAlign = 1;
      portalign.mWPixSize = w;
      portalign.mHPixSize = h;
      portalign.mStrideByteAlign[0] = 1;
      portalign.mStrideByteSize[0] = getStrideByteSize(
          portalign.mWPixSize, portalign.mStrideByteAlign[0], 32);
      break;
    // PQDIP
    case IMG_PORT_PIMGI:
      portalign.mWPixAlign = 1;
      portalign.mHPixAlign = 1;
      portalign.mWPixSize = w;
      portalign.mHPixSize = h;
      switch (eImgFmt) {
        case eImgFmt_YUY2:
        case eImgFmt_YVYU:
        case eImgFmt_UYVY:
        case eImgFmt_VYUY:
          portalign.mStrideByteAlign[0] = 4;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize * 2, portalign.mStrideByteAlign[0], 8);
          break;
        case eImgFmt_NV12:
        case eImgFmt_NV21:
        case eImgFmt_NV16:
        case eImgFmt_NV61:
        case eImgFmt_I420:
        case eImgFmt_YV12:
        case eImgFmt_I422:
        case eImgFmt_YV16:
        case eImgFmt_Y8:
          portalign.mStrideByteAlign[0] = 4;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          break;
        case eImgFmt_MTK_YUYV_Y210:
        case eImgFmt_MTK_YVYU_Y210:
        case eImgFmt_MTK_UYVY_Y210:
        case eImgFmt_MTK_VYUY_Y210:
          portalign.mStrideByteAlign[0] = 4;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize * 2, portalign.mStrideByteAlign[0], 10);
          break;
        case eImgFmt_MTK_YUV_P210:
        case eImgFmt_MTK_YVU_P210:
        case eImgFmt_MTK_YUV_P210_3PLANE:
        case eImgFmt_MTK_YUV_P010:
        case eImgFmt_MTK_YVU_P010:
        case eImgFmt_MTK_YUV_P010_3PLANE:
          portalign.mStrideByteAlign[0] = 4;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 10);
          break;
        case eImgFmt_MTK_YUV_P012:
        case eImgFmt_MTK_YVU_P012:
          portalign.mStrideByteAlign[0] = 4;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 12);
          break;
        case eImgFmt_YUYV_Y210:
        case eImgFmt_YVYU_Y210:
        case eImgFmt_UYVY_Y210:
        case eImgFmt_VYUY_Y210:
          portalign.mStrideByteAlign[0] = 4;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize * 2, portalign.mStrideByteAlign[0], 16);
          break;
        case eImgFmt_YUV_P210:
        case eImgFmt_YVU_P210:
        case eImgFmt_YUV_P210_3PLANE:
        case eImgFmt_YUV_P010:
        case eImgFmt_YVU_P010:
        case eImgFmt_YUV_P010_3PLANE:
        case eImgFmt_YUV_P012:
        case eImgFmt_YVU_P012:
          portalign.mStrideByteAlign[0] = 4;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 16);
          break;
        default:
          LOG_ERR("port(%d) No this fmt(0x%x)", PortIdx, eImgFmt);
          break;
      }
      break;
    case IMG_PORT_WDMAO:
    case IMG_PORT_WROTO:
      portalign.mWPixSize = w;
      portalign.mHPixSize = h;
      portalign.mStrideByteAlign[0] = 16;
      switch (eImgFmt) {
        case eImgFmt_RGB565:
          portalign.mPlaneCnt = 1;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          break;
        case eImgFmt_RGB888:
          portalign.mPlaneCnt = 1;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          break;
        case eImgFmt_RGBA8888:
          portalign.mPlaneCnt = 1;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          break;
        case eImgFmt_BGRA8888:
          portalign.mPlaneCnt = 1;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          break;
        case eImgFmt_YUY2:
          portalign.mPlaneCnt = 1;
          portalign.mWPixAlign = 1;
          portalign.mWPixSize = getWPixSize(w, portalign.mWPixAlign);
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          break;
        case eImgFmt_YVYU:
          portalign.mPlaneCnt = 1;
          portalign.mWPixAlign = 1;
          portalign.mWPixSize = getWPixSize(w, portalign.mWPixAlign);
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          break;
        case eImgFmt_Y8:
          portalign.mPlaneCnt = 1;
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          break;
        case eImgFmt_I420:
          portalign.mPlaneCnt = 3;
          portalign.mWPixAlign = 1;
          portalign.mHPixAlign = 1;
          portalign.mWPixSize = getWPixSize(w, portalign.mWPixAlign);
          portalign.mHPixSize = getWPixSize(h, portalign.mHPixAlign);
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          break;
        case eImgFmt_NV12:
          portalign.mPlaneCnt = 2;
          portalign.mWPixAlign = 1;
          portalign.mHPixAlign = 1;
          portalign.mWPixSize = getWPixSize(w, portalign.mWPixAlign);
          portalign.mHPixSize = getWPixSize(h, portalign.mHPixAlign);
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          break;
        case eImgFmt_NV21:
          portalign.mPlaneCnt = 2;
          portalign.mWPixAlign = 1;
          portalign.mHPixAlign = 1;
          portalign.mWPixSize = getWPixSize(w, portalign.mWPixAlign);
          portalign.mHPixSize = getWPixSize(h, portalign.mHPixAlign);
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 8);
          break;
        case eImgFmt_YUV_P010:
          portalign.mPlaneCnt = 2;
          portalign.mWPixAlign = 1;
          portalign.mHPixAlign = 1;
          portalign.mWPixSize = getWPixSize(w, portalign.mWPixAlign);
          portalign.mHPixSize = getWPixSize(h, portalign.mHPixAlign);
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 16);
          break;
        case eImgFmt_YVU_P010:
          portalign.mPlaneCnt = 2;
          portalign.mWPixAlign = 1;
          portalign.mHPixAlign = 1;
          portalign.mWPixSize = getWPixSize(w, portalign.mWPixAlign);
          portalign.mHPixSize = getWPixSize(h, portalign.mHPixAlign);
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 16);
          break;
        case eImgFmt_MTK_YUV_P010:
          portalign.mPlaneCnt = 2;
          portalign.mWPixAlign = 1;
          portalign.mHPixAlign = 1;
          portalign.mWPixSize = getWPixSize(w, portalign.mWPixAlign);
          portalign.mHPixSize = getWPixSize(h, portalign.mHPixAlign);
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 10);
          break;
        case eImgFmt_MTK_YVU_P010:
          portalign.mPlaneCnt = 2;
          portalign.mWPixAlign = 1;
          portalign.mHPixAlign = 1;
          portalign.mWPixSize = getWPixSize(w, portalign.mWPixAlign);
          portalign.mHPixSize = getWPixSize(h, portalign.mHPixAlign);
          portalign.mStrideByteSize[0] = getStrideByteSize(
              portalign.mWPixSize, portalign.mStrideByteAlign[0], 10);
          break;

        default:
          LOG_ERR("port(%d) No this fmt(0x%x)", PortIdx, eImgFmt);
          break;
      }
      break;
    default:
      LOG_ERR("No this port(%d)", PortIdx);
      break;
  }

port_e:
  return portalign;
}

/******************************************************************************
 *
 ******************************************************************************/
MBOOL IsPortFmtSupport(IMG_PORT PortIdx, NSCam::EImageFormat eImgFmt) {
  switch (PortIdx) {
    // DIP
    case IMG_PORT_IMGI:
    case IMG_PORT_VIPI:
    case IMG_PORT_IMG3O:
      switch (eImgFmt) {
        case eImgFmt_YUY2:
        case eImgFmt_YVYU:
        case eImgFmt_UYVY:
        case eImgFmt_VYUY:
        case eImgFmt_NV12:
        case eImgFmt_NV21:
        case eImgFmt_NV16:
        case eImgFmt_NV61:
        case eImgFmt_I420:
        case eImgFmt_YV12:
        case eImgFmt_I422:
        case eImgFmt_YV16:
        case eImgFmt_MTK_YUYV_Y210:
        case eImgFmt_MTK_YVYU_Y210:
        case eImgFmt_MTK_UYVY_Y210:
        case eImgFmt_MTK_VYUY_Y210:
        case eImgFmt_MTK_YUV_P210:
        case eImgFmt_MTK_YVU_P210:
        case eImgFmt_MTK_YUV_P210_3PLANE:
        case eImgFmt_MTK_YUV_P010:
        case eImgFmt_MTK_YVU_P010:
        case eImgFmt_MTK_YUV_P010_3PLANE:
        case eImgFmt_YUYV_Y210:
        case eImgFmt_YVYU_Y210:
        case eImgFmt_UYVY_Y210:
        case eImgFmt_VYUY_Y210:
        case eImgFmt_YUV_P210:
        case eImgFmt_YVU_P210:
        case eImgFmt_YUV_P210_3PLANE:
        case eImgFmt_YUV_P010:
        case eImgFmt_YVU_P010:
        case eImgFmt_YUV_P010_3PLANE:
        case eImgFmt_MTK_YUV_P012:
        case eImgFmt_MTK_YVU_P012:
        case eImgFmt_YUV_P012:
        case eImgFmt_YVU_P012:
        case eImgFmt_Y8:
          return MTRUE;
          break;
        default:
          return MFALSE;
          break;
      }
      break;
    case IMG_PORT_IMG2O:
    case IMG_PORT_IMG4O:
      switch (eImgFmt) {
        case eImgFmt_NV12:
        case eImgFmt_NV21:
        case eImgFmt_MTK_YUV_P010:
        case eImgFmt_MTK_YVU_P010:
        case eImgFmt_YUV_P010:
        case eImgFmt_YVU_P010:
        case eImgFmt_MTK_YUV_P012:
        case eImgFmt_MTK_YVU_P012:
        case eImgFmt_YUV_P012:
        case eImgFmt_YVU_P012:
        case eImgFmt_Y8:
          return MTRUE;
        default:
          return MFALSE;
          break;
      }
      break;
    case IMG_PORT_REC_DSI:
    case IMG_PORT_REC_DPI:
    case IMG_PORT_REC_PREI:
      switch (eImgFmt) {
        case eImgFmt_NV12:
        case eImgFmt_NV21:
        case eImgFmt_MTK_YUV_P010:
        case eImgFmt_MTK_YVU_P010:
        case eImgFmt_YUV_P010:
        case eImgFmt_YVU_P010:
        case eImgFmt_MTK_YUV_P012:
        case eImgFmt_MTK_YVU_P012:
        case eImgFmt_YUV_P012:
        case eImgFmt_YVU_P012:
          return MTRUE;
        default:
          return MFALSE;
          break;
      }
      break;
    case IMG_PORT_TNRWI:
    case IMG_PORT_TNRMI:
    case IMG_PORT_TNRCI:
    case IMG_PORT_TNRVBI:
    case IMG_PORT_TNRWO:
    case IMG_PORT_TNRMO:
    case IMG_PORT_CNR_BLURMAPI:
    case IMG_PORT_LFEOI:
    case IMG_PORT_RFEOI:
    case IMG_PORT_FMO:
    case IMG_PORT_TNRAIMI:
    case IMG_PORT_EECSI:
    case IMG_PORT_SNRCSI:
    case IMG_PORT_SNRAIMI:
    case IMG_PORT_CSMCSI:
      switch (eImgFmt) {
        case eImgFmt_Y8:
        case eImgFmt_BAYER8:
        case eImgFmt_STA_BYTE:
          return MTRUE;
        default:
          return MFALSE;
          break;
      }
      break;
    case IMG_PORT_TNRLFDI:
      switch (eImgFmt) {
        case eImgFmt_NV12:
        case eImgFmt_NV21:
          return MTRUE;
        default:
          return MFALSE;
          break;
      }
      break;
    case IMG_PORT_TNRSI:
    case IMG_PORT_TNRSO:
    case IMG_PORT_CSMCSO:
      switch (eImgFmt) {
        case eImgFmt_STA_4BYTE:
          return MTRUE;
        default:
          return MFALSE;
          break;
      }
      break;
    /**************************************************************************
     * WPE Part
     **************************************************************************/
    case IMG_PORT_WPE_WPEI:
    case IMG_PORT_WPE_TNR_WPEI:
      //
      switch (eImgFmt) {
        case eImgFmt_UYVY:
        case eImgFmt_YUY2:
        case eImgFmt_YVYU:
        case eImgFmt_VYUY:
        case eImgFmt_NV12:
        case eImgFmt_NV21:
        case eImgFmt_I420:
        case eImgFmt_YV12:
        case eImgFmt_Y8:
        case eImgFmt_MTK_YUYV_Y210:
        case eImgFmt_MTK_YVYU_Y210:
        case eImgFmt_MTK_UYVY_Y210:
        case eImgFmt_MTK_VYUY_Y210:
        case eImgFmt_MTK_YUV_P010:
        case eImgFmt_MTK_YVU_P010:
        case eImgFmt_MTK_YUV_P010_3PLANE:
        case eImgFmt_YUYV_Y210:
        case eImgFmt_YVYU_Y210:
        case eImgFmt_UYVY_Y210:
        case eImgFmt_VYUY_Y210:
        case eImgFmt_YUV_P010:
        case eImgFmt_YVU_P010:
        case eImgFmt_YUV_P010_3PLANE:
        case eImgFmt_MTK_YUV_P012:
        case eImgFmt_MTK_YVU_P012:
        case eImgFmt_YUV_P012:
        case eImgFmt_YVU_P012:
        case eImgFmt_UFBC_NV12:
        case eImgFmt_UFBC_YUV_P010:
        case eImgFmt_UFBC_YUV_P012:
        case eImgFmt_BAYER8:
        case eImgFmt_BAYER10:
        case eImgFmt_BAYER12:
        case eImgFmt_BAYER8_UNPAK:
        case eImgFmt_BAYER10_UNPAK:
        case eImgFmt_BAYER12_UNPAK:
        case eImgFmt_UFBC_BAYER8:
        case eImgFmt_UFBC_BAYER10:
        case eImgFmt_UFBC_BAYER12:
        case eImgFmt_FG_BAYER8_PAK_2PLANE:
        case eImgFmt_FG_BAYER10_PAK_2PLANE:
        case eImgFmt_FG_BAYER12_PAK_2PLANE:
#if 0  // not implement
        case eImgFmt_FG_BAYER8_UNPAK_2PLANE:
        case eImgFmt_FG_BAYER10_UNPAK_2PLANE:
        case eImgFmt_FG_BAYER12_UNPAK_2PLANE:
        case eImgFmt_RGB8_PAK_3PLANE:
        case eImgFmt_RGB10_PAK_3PLANE:
        case eImgFmt_RGB12_PAK_3PLANE:
        case eImgFmt_RGB8_UNPAK_3PLANE:
        case eImgFmt_RGB10_UNPAK_3PLANE:
        case eImgFmt_RGB12_UNPAK_3PLANE:
#endif
          return MTRUE;
        default:
          return MFALSE;
      }
      //
      break;
    case IMG_PORT_WPE_VECI:
    case IMG_PORT_WPE_TNR_VECI:
      switch (eImgFmt) {
        case eImgFmt_WARP_2PLANE:
          return MTRUE;
        default:
          return MFALSE;
      }
      break;
    case IMG_PORT_WPE_PSP_COEFFI:
    case IMG_PORT_WPE_TNR_PSP_COEFFI:
      switch (eImgFmt) {
        case eImgFmt_STA_4BYTE:
          return MTRUE;
        default:
          return MFALSE;
      }
      break;
    case IMG_PORT_WPE_WPEO:
    case IMG_PORT_WPE_TNR_WPEO:
      //
      switch (eImgFmt) {
        case eImgFmt_UYVY:
        case eImgFmt_YUY2:
        case eImgFmt_YVYU:
        case eImgFmt_VYUY:
        case eImgFmt_NV12:
        case eImgFmt_NV21:
        case eImgFmt_Y8:
        case eImgFmt_MTK_YUYV_Y210:
        case eImgFmt_MTK_YVYU_Y210:
        case eImgFmt_MTK_UYVY_Y210:
        case eImgFmt_MTK_VYUY_Y210:
        case eImgFmt_MTK_YUV_P010:
        case eImgFmt_MTK_YVU_P010:
        case eImgFmt_YUYV_Y210:
        case eImgFmt_YVYU_Y210:
        case eImgFmt_UYVY_Y210:
        case eImgFmt_VYUY_Y210:
        case eImgFmt_YUV_P010:
        case eImgFmt_YVU_P010:
        case eImgFmt_MTK_YUV_P012:
        case eImgFmt_MTK_YVU_P012:
        case eImgFmt_YUV_P012:
        case eImgFmt_YVU_P012:
        case eImgFmt_BAYER8:
        case eImgFmt_BAYER10:
        case eImgFmt_BAYER12:
        case eImgFmt_BAYER8_UNPAK:
        case eImgFmt_BAYER10_UNPAK:
        case eImgFmt_BAYER12_UNPAK:
          return MTRUE;
        default:
          return MFALSE;
      }
      //
      break;
    case IMG_PORT_WPE_MSKO:
    case IMG_PORT_WPE_TNR_MSKO:
      switch (eImgFmt) {
        case eImgFmt_STA_BYTE:
        case eImgFmt_Y8:
          return MTRUE;
        default:
          return MFALSE;
      }
      break;
    // PQDIP
    case IMG_PORT_PIMGI:
      switch (eImgFmt) {
        case eImgFmt_YUY2:
        case eImgFmt_YVYU:
        case eImgFmt_UYVY:
        case eImgFmt_VYUY:
        case eImgFmt_NV12:
        case eImgFmt_NV21:
        case eImgFmt_NV16:
        case eImgFmt_NV61:
        case eImgFmt_I420:
        case eImgFmt_YV12:
        case eImgFmt_I422:
        case eImgFmt_YV16:
        case eImgFmt_MTK_YUYV_Y210:
        case eImgFmt_MTK_YVYU_Y210:
        case eImgFmt_MTK_UYVY_Y210:
        case eImgFmt_MTK_VYUY_Y210:
        case eImgFmt_MTK_YUV_P210:
        case eImgFmt_MTK_YVU_P210:
        case eImgFmt_MTK_YUV_P210_3PLANE:
        case eImgFmt_MTK_YUV_P010:
        case eImgFmt_MTK_YVU_P010:
        case eImgFmt_MTK_YUV_P010_3PLANE:
        case eImgFmt_YUYV_Y210:
        case eImgFmt_YVYU_Y210:
        case eImgFmt_UYVY_Y210:
        case eImgFmt_VYUY_Y210:
        case eImgFmt_YUV_P210:
        case eImgFmt_YVU_P210:
        case eImgFmt_YUV_P210_3PLANE:
        case eImgFmt_YUV_P010:
        case eImgFmt_YVU_P010:
        case eImgFmt_YUV_P010_3PLANE:
        case eImgFmt_MTK_YUV_P012:
        case eImgFmt_MTK_YVU_P012:
        case eImgFmt_YUV_P012:
        case eImgFmt_YVU_P012:
        case eImgFmt_Y8:
          return MTRUE;
          break;
        default:
          return MFALSE;
          break;
      }
      break;
    case IMG_PORT_WDMAO:
    case IMG_PORT_WROTO:
      switch (eImgFmt) {
        case eImgFmt_RGB565:
        case eImgFmt_RGB888:
        case eImgFmt_RGBA8888:
        case eImgFmt_BGRA8888:
        case eImgFmt_YUY2:
        case eImgFmt_YVYU:
        case eImgFmt_Y8:
        case eImgFmt_YV12:
        case eImgFmt_I420:
        case eImgFmt_NV12:
        case eImgFmt_NV21:
        case eImgFmt_YUV_P010:
        case eImgFmt_YVU_P010:
        case eImgFmt_MTK_YUV_P010:
        case eImgFmt_MTK_YVU_P010:
        case eImgFmt_AFBC_NV12:
        case eImgFmt_AFBC_NV21:
        case eImgFmt_AFBC_YUV_P010:
          return MTRUE;
        default:
          return MFALSE;
          break;
      }
      break;
    // TRAW/LTRAW
    case IMG_PORT_TIMGI:
    case IMG_PORT_LTIMGI:
      switch (eImgFmt) {
        case eImgFmt_BAYER8:
        case eImgFmt_BAYER10:
        case eImgFmt_BAYER12:
        case eImgFmt_RGB565:
        case eImgFmt_RGB888:
        case eImgFmt_RGB8_PAK_3PLANE:
        case eImgFmt_RGB10_PAK_3PLANE:
        case eImgFmt_RGB12_PAK_3PLANE:
        case eImgFmt_FG_BAYER8_PAK_3PLANE:
        case eImgFmt_FG_BAYER10_PAK_3PLANE:
        case eImgFmt_FG_BAYER12_PAK_3PLANE:
        case eImgFmt_STA_BYTE:
        case eImgFmt_YUY2:
        case eImgFmt_YVYU:
        case eImgFmt_UYVY:
        case eImgFmt_VYUY:
        case eImgFmt_NV12:
        case eImgFmt_NV21:
        case eImgFmt_NV16:
        case eImgFmt_NV61:
        case eImgFmt_I420:
        case eImgFmt_YV12:
        case eImgFmt_I422:
        case eImgFmt_YV16:
        case eImgFmt_MTK_YUYV_Y210:
        case eImgFmt_MTK_YVYU_Y210:
        case eImgFmt_MTK_UYVY_Y210:
        case eImgFmt_MTK_VYUY_Y210:
        case eImgFmt_MTK_YUV_P210:
        case eImgFmt_MTK_YVU_P210:
        case eImgFmt_MTK_YUV_P210_3PLANE:
        case eImgFmt_MTK_YUV_P010:
        case eImgFmt_MTK_YVU_P010:
        case eImgFmt_MTK_YUV_P010_3PLANE:
        case eImgFmt_MTK_YUV_P012:
        case eImgFmt_MTK_YVU_P012:
        case eImgFmt_Y8:
          return MTRUE;
        default:
          break;
      }
      return MFALSE;
    case IMG_PORT_TIMGO:
      switch (eImgFmt) {
        case eImgFmt_BAYER8:
        case eImgFmt_BAYER10:
        case eImgFmt_BAYER12:
        case eImgFmt_RGB48:
          return MTRUE;
        default:
          break;
      }
      return MFALSE;
    case IMG_PORT_TYUVO:
      switch (eImgFmt) {
        case eImgFmt_RGB8_PAK_3PLANE:
        case eImgFmt_RGB10_PAK_3PLANE:
        case eImgFmt_RGB12_PAK_3PLANE:
        case eImgFmt_FG_BAYER8_PAK_3PLANE:
        case eImgFmt_FG_BAYER10_PAK_3PLANE:
        case eImgFmt_FG_BAYER12_PAK_3PLANE:
        case eImgFmt_STA_BYTE:
        case eImgFmt_YUY2:
        case eImgFmt_YVYU:
        case eImgFmt_UYVY:
        case eImgFmt_VYUY:
        case eImgFmt_NV12:
        case eImgFmt_NV21:
        case eImgFmt_NV16:
        case eImgFmt_NV61:
        case eImgFmt_I420:
        case eImgFmt_YV12:
        case eImgFmt_I422:
        case eImgFmt_YV16:
        case eImgFmt_MTK_YUYV_Y210:
        case eImgFmt_MTK_YVYU_Y210:
        case eImgFmt_MTK_UYVY_Y210:
        case eImgFmt_MTK_VYUY_Y210:
        case eImgFmt_MTK_YUV_P210:
        case eImgFmt_MTK_YVU_P210:
        case eImgFmt_MTK_YUV_P210_3PLANE:
        case eImgFmt_MTK_YUV_P010:
        case eImgFmt_MTK_YVU_P010:
        case eImgFmt_MTK_YUV_P010_3PLANE:
        case eImgFmt_MTK_YUV_P012:
        case eImgFmt_MTK_YVU_P012:
        case eImgFmt_Y8:
          return MTRUE;
        default:
          break;
      }
      return MFALSE;
    case IMG_PORT_TYUV2O:
    case IMG_PORT_TYUV3O:
    case IMG_PORT_TYUV4O:
    case IMG_PORT_LTYUV2O:
    case IMG_PORT_LTYUV3O:
    case IMG_PORT_LTYUV4O:
      switch (eImgFmt) {
        case eImgFmt_STA_BYTE:
        case eImgFmt_NV12:
        case eImgFmt_NV21:
        case eImgFmt_MTK_YUV_P010:
        case eImgFmt_MTK_YVU_P010:
        case eImgFmt_MTK_YUV_P012:
        case eImgFmt_MTK_YVU_P012:
        case eImgFmt_Y8:
          return MTRUE;
        default:
          break;
      }
      return MFALSE;
    case IMG_PORT_TYUV5O:
    case IMG_PORT_LTYUV5O:
      switch (eImgFmt) {
        case eImgFmt_STA_BYTE:
        case eImgFmt_Y8:
          return MTRUE;
        default:
          break;
      }
      return MFALSE;
    default:
      LOG_ERR("No this port:%d", PortIdx);
      return MFALSE;
      break;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
MUINT32 queryPortByteSize(IMG_PORT ImgPortIdx) {
  switch (ImgPortIdx) {
    case IMG_PORT_ME_L0_RMVI:
      LOG_INF("L0RMV buf size:%d\n", MTK_IMG_ME_L0RMV_BUFFER_SIZE);
      return (MTK_IMG_ME_L0RMV_BUFFER_SIZE);
    case IMG_PORT_ME_L1_RMVI:
      LOG_INF("L1RMV buf size:%d\n", MTK_IMG_ME_L1RMV_BUFFER_SIZE);
      return (MTK_IMG_ME_L1RMV_BUFFER_SIZE);
    case IMG_PORT_ME_L0_WMVO:
      LOG_INF("L0WMV buf size:%d\n", MTK_IMG_ME_L0WMV_BUFFER_SIZE);
      return (MTK_IMG_ME_L0WMV_BUFFER_SIZE);
    case IMG_PORT_ME_L1_WMVO:
      LOG_INF("L1WMV buf size:%d\n", MTK_IMG_ME_L1WMV_BUFFER_SIZE);
      return (MTK_IMG_ME_L1WMV_BUFFER_SIZE);
    default:
      LOG_ERR("Can't get Port Index Size:%d", ImgPortIdx);
      break;
  }
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MUINT32 getWPixSize(MUINT32 w, MUINT32 align) {
  return (w + (align - 1)) / align * align;
}
/******************************************************************************
 *
 ******************************************************************************/
MUINT32 getStrideByteSize(MUINT32 w, MUINT32 align, MUINT32 pixDepth) {
  return (w * pixDepth + (8 * align - 1)) / (8 * align) * align;
}
};  // namespace NSImgStream
};  // namespace NSCam
