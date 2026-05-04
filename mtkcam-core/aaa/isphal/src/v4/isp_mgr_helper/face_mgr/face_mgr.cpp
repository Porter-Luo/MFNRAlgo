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
/* MediaTek Inc. (C) 2010. All rights reserved.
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

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
"AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
PRINCIPLES.
 ************************************************************************************************/
#define LOG_TAG "face_mgr"

#include <MTKDetection.h>  // FD_MAX_FACE_NUM
#include <face_mgr/face_mgr.h>

// utils
#include <Log_util.h>
#include <aaa_types.h>
#include <aaahal/source/Hal3A/utils/property_utils.h>
#include <assert.h>
#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOG
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

// For systrace
#include <aaa_trace.h>
#include <mtkcam-interfaces/utils/std/Trace.h>

#include <memory>
#include <unordered_map>
#include <utility>

#include "mtkcam-impl/utils/std/TracePlatform.h"  // CAM_TRACE_NAME

#define MY_INST std::weak_ptr<FaceMgr>
typedef std::pair<size_t, uint64_t> myIns;
struct my_hash {
  std::size_t operator()(const myIns& ins) const {
    return ins.first ^ ins.second;
  }
};
static std::unordered_map<myIns, MY_INST, my_hash> gMultitonFaceMgr;

static std::mutex g_multiton_lock;

namespace NSIspTuning {

std::shared_ptr<FaceMgr> FaceMgr::createInstance(uint32_t const sensor_idx,
                                                 uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<FaceMgr> rSingleton =
      gMultitonFaceMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() == nullptr) {
    rSingleton = std::make_shared<FaceMgr>(sensor_idx, user_id);

    gMultitonFaceMgr[std::make_pair(sensor_idx, user_id)] = rSingleton;

    HAL_LLD0("allocate instance for idx %u, user id %lu, addr (%p)",
             sensor_idx, user_id, rSingleton.get());
  }

  return rSingleton;
}

std::shared_ptr<FaceMgr> FaceMgr::getInstance(uint32_t const sensor_idx,
                                              uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<FaceMgr> rSingleton =
      gMultitonFaceMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() != nullptr) {
    return rSingleton;
  } else {
    HAL_LLE0("You must create instance before get !!! (%u, %lu)", sensor_idx,
             user_id);

    return nullptr;
  }
}

FaceMgr::FaceMgr(uint32_t const sensor_idx, uint64_t const user_id)
    : m_sensor_index(sensor_idx), m_user_id(user_id), m_log_en(0) {
  CAM_TRACE_NAME("FaceMgr_Constructor");
  m_log_en = mtk::isphal::GET_PROP("vendor.debug.isp.p2_face.log_en", 0);
}

#define FACE_INFO 4   // Face, Fare_origin, Reye, Leye
#define INFO_POINT 2  // Each info has 2 point. (Top-Left, Bottom-Right)
#define POINT_VAL 2   // Each point has 2 val. (x ,y)

bool FaceMgr::fwAlgoCalculate_FdByWarp(
    mtk::isphal::v1_0::IspBlockControl* ctrl) {
  HAL_LLSUD2_IF(m_log_en, "feature(%d), stage(%s), ReqID(%lu), faceMagicNo(%d)",
                ctrl->base_imgsys->
                  rMapping_Info_with_sys_info.mapping_info.eFeature,
                Stage_str[
                  ctrl->base_imgsys->
                    rMapping_Info_with_sys_info.mapping_info.eStage].c_str(),
                ctrl->base->u8Id, ctrl->base->rFdInfo.FD_magicNo);

  ctrl->base_imgsys->rFdInfo_p2Domain = ctrl->base->rFdInfo;

  HAL_LLSUD2_IF(
      m_log_en,
      "afterWarp(%d), feature(%d), scale(%d), TG(%lu, %lu), P1 FullSize (%d), "
      "P1 Crop(xywh)=(%d, %d, %lu, %lu), P1 Out(%lu, %lu)",
      ctrl->base_imgsys->rFdInfo_p2Domain.bAfterWarping,
      ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eFeature,
      ctrl->base_imgsys->tnr_fw_config.scaleIndex,
      ctrl->base->rCropRzInfo.sTGout.width(),
      ctrl->base->rCropRzInfo.sTGout.height(),
      ctrl->base_imgsys->rCropRzInfo.bP1_FullSize,
      ctrl->base_imgsys->rCropRzInfo.rP1_Crop.pos().x(),
      ctrl->base_imgsys->rCropRzInfo.rP1_Crop.pos().y(),
      ctrl->base_imgsys->rCropRzInfo.rP1_Crop.size().width(),
      ctrl->base_imgsys->rCropRzInfo.rP1_Crop.size().height(),
      ctrl->base_imgsys->rCropRzInfo.rP1_OutSize.width(),
      ctrl->base_imgsys->rCropRzInfo.rP1_OutSize.height());

  // FD Coordinate Transformation
  // Step1. P1 Crop,Resize
  NSCam::FDUtil::InResizeParam p1CropRzInfo = {};

  // Step2. Warping
  NSCam::FDUtil::WarpParam warpInfo = {};

  // Step3. SW Crop, Resize & TRAW Resize Effect
  NSCam::FDUtil::OutResizeParam swCropRzInfo = {};

  // Step4. Other Info
  int faceNUM = ctrl->base->rFdInfo.FaceNum;
  HAL_LLSUD2_IF(m_log_en, "face Num(%d)", faceNUM);
  int fd_point[FD_MAX_FACE_NUM * FACE_INFO * INFO_POINT * POINT_VAL] = {};

  input_info in(ctrl, p1CropRzInfo, warpInfo, swCropRzInfo, fd_point);

  if (pack_input(in)) {
    NSCam::FDUtil::fwAlgoCalculate_CoordinateTransformByWarpInfo(
        fd_point, (faceNUM * FACE_INFO * INFO_POINT), p1CropRzInfo, warpInfo,
        swCropRzInfo, fd_point);
    output_info out;
    out.ctrl = ctrl;
    out.fd_point = fd_point;
    pack_output(out);

    ctrl->base_imgsys->rFdInfo_p2Domain.bISPRecalculation = true;
    return true;
  } else {
    return false;
  }
}

bool FaceMgr::pack_input(input_info& in) {
  if (prepare_InResizeParam(in) && prepare_WarpParam(in) &&
      prepare_OutResizeParam(in) && special_case_handling(in) &&
      prepare_fd_point(in)) {
    return true;
  } else {
    return false;
  }
}

bool FaceMgr::prepare_InResizeParam(input_info& in) {
  mtk::isphal::v1_0::IspBlockControl* ctrl = in.ctrl;
  NSCam::FDUtil::InResizeParam& p1CropRzInfo = in.p1CropRzInfo;

  p1CropRzInfo.flagInResize = !ctrl->base_imgsys->rCropRzInfo.bP1_FullSize;

  if (p1CropRzInfo.flagInResize) {
    if ((ctrl->base_imgsys->rCropRzInfo.rP1_Crop.size().width() == 0) ||
        (ctrl->base_imgsys->rCropRzInfo.rP1_Crop.size().height() == 0)) {
      HAL_LLSUD2_IF(m_log_en, "P1 Crop Out Size Error");
      ctrl->base_imgsys->rFdInfo_p2Domain.bISPRecalculation = false;
      return false;
    }

    p1CropRzInfo.resizeOffset.x =
        ctrl->base_imgsys->rCropRzInfo.rP1_Crop.pos().x();
    p1CropRzInfo.resizeOffset.y =
        ctrl->base_imgsys->rCropRzInfo.rP1_Crop.pos().y();

    p1CropRzInfo.resizeScale.w = static_cast<int>(
        ctrl->base_imgsys->rCropRzInfo.rP1_OutSize.width() * 1024 /
        ctrl->base_imgsys->rCropRzInfo.rP1_Crop.size().width());

    p1CropRzInfo.resizeScale.h = static_cast<int>(
        ctrl->base_imgsys->rCropRzInfo.rP1_OutSize.height() * 1024 /
        ctrl->base_imgsys->rCropRzInfo.rP1_Crop.size().height());

    HAL_LLSUD2_IF(m_log_en,
                  "InResizeParam CropRz En (%d), Ofst(%d, %d),"
                  "ratio_x1024 (%d, %d)",
                  p1CropRzInfo.flagInResize, p1CropRzInfo.resizeOffset.x,
                  p1CropRzInfo.resizeOffset.y, p1CropRzInfo.resizeScale.w,
                  p1CropRzInfo.resizeScale.h);
  }

  HAL_LLSUD2_IF(m_log_en,
                "WarpOut(%d, %d) SW Crop (xywh)=(%d, %d, %lu, %lu), "
                "P2 inSize (%lu, %lu)",
                ctrl->base_imgsys->rWarpingInfo.CRT_CROP_WD,
                ctrl->base_imgsys->rWarpingInfo.CRT_CROP_HT,
                ctrl->base_imgsys->rCropRzInfo.rP2In_SW_Crop.pos().x(),
                ctrl->base_imgsys->rCropRzInfo.rP2In_SW_Crop.pos().y(),
                ctrl->base_imgsys->rCropRzInfo.rP2In_SW_Crop.size().width(),
                ctrl->base_imgsys->rCropRzInfo.rP2In_SW_Crop.size().height(),
                ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.width(),
                ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.height());
  return true;
}

bool FaceMgr::prepare_WarpParam(input_info& in) {
  mtk::isphal::v1_0::IspBlockControl* ctrl = in.ctrl;
  NSCam::FDUtil::WarpParam& warpInfo = in.warpInfo;
  warpInfo.warpXArray = reinterpret_cast<int*>(ctrl->warp_map_x.getVa());
  warpInfo.warpYArray = reinterpret_cast<int*>(ctrl->warp_map_y.getVa());

  warpInfo.flagWarp =
      (warpInfo.warpXArray && warpInfo.warpYArray) ? true : false;

  if (warpInfo.flagWarp) {
    warpInfo.warpBufferSize.w = ctrl->warp_map_x.getBufferSize();
    warpInfo.warpBufferSize.h = ctrl->warp_map_y.getBufferSize();

    // note that grid of warp_map_x and warp_map_y are the same.
    warpInfo.warpMapSize.w = static_cast<int>(ctrl->warp_map_x.getWidth());
    warpInfo.warpMapSize.h = static_cast<int>(ctrl->warp_map_x.getHeight());

    // note that stride of warp_map_x and warp_map_y are the same.
    warpInfo.warpStride = ctrl->warp_map_x.getStride();
    warpInfo.outSize.w = ctrl->base_imgsys->rWarpingInfo.CRT_CROP_WD;
    warpInfo.outSize.h = ctrl->base_imgsys->rWarpingInfo.CRT_CROP_HT;
  }

  HAL_LLSUD2_IF(m_log_en,
                "warpInfo En(%d), warpX(%p, %d), warpY(%p, %d) stride(%d), "
                "WarpGrid(%d, %d), WarpOut(%d, %d)",
                warpInfo.flagWarp, warpInfo.warpXArray,
                warpInfo.warpBufferSize.w, warpInfo.warpYArray,
                warpInfo.warpBufferSize.h, warpInfo.warpStride,
                warpInfo.warpMapSize.w, warpInfo.warpMapSize.h,
                warpInfo.outSize.w, warpInfo.outSize.h);
  return true;
}

bool FaceMgr::prepare_OutResizeParam(input_info& in) {
  mtk::isphal::v1_0::IspBlockControl* ctrl = in.ctrl;
  NSCam::FDUtil::InResizeParam& p1CropRzInfo = in.p1CropRzInfo;
  NSCam::FDUtil::WarpParam& warpInfo = in.warpInfo;
  NSCam::FDUtil::OutResizeParam& swCropRzInfo = in.swCropRzInfo;
  int srcWidth, srcHeight = 0;

  swCropRzInfo.flagOutResize = false;
  swCropRzInfo.resizeOffset.x = 0;
  swCropRzInfo.resizeOffset.y = 0;

  if (ctrl->base_imgsys->rCropRzInfo.bP2In_SW_Crop_En) {
    swCropRzInfo.flagOutResize = true;
    swCropRzInfo.resizeOffset.x =
        ctrl->base_imgsys->rCropRzInfo.rP2In_SW_Crop.pos().x();
    swCropRzInfo.resizeOffset.y =
        ctrl->base_imgsys->rCropRzInfo.rP2In_SW_Crop.pos().y();
    srcWidth = ctrl->base_imgsys->rCropRzInfo.rP2In_SW_Crop.size().width();
    srcHeight = ctrl->base_imgsys->rCropRzInfo.rP2In_SW_Crop.size().height();
  } else if (warpInfo.flagWarp) {
    srcWidth = ctrl->base_imgsys->rWarpingInfo.CRT_CROP_WD;
    srcHeight = ctrl->base_imgsys->rWarpingInfo.CRT_CROP_HT;
  } else {
    srcWidth = ctrl->base_imgsys->rCropRzInfo.rP1_OutSize.width();
    srcHeight = ctrl->base_imgsys->rCropRzInfo.rP1_OutSize.height();
  }

  // consider resize
  if ((srcWidth != ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.width()) ||
      (srcHeight != ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.height())) {
    swCropRzInfo.flagOutResize = true;
  }

  // have to consider 3 case:
  // 1. only crop 2. only resize 3. crop + resize
  // note: resize include TRAW recontructor small img effect
  if (swCropRzInfo.flagOutResize) {
    if (srcWidth == 0 || srcHeight == 0) {
      HAL_LLSUD2_IF(m_log_en, "Before P2 Resize, Src Size Error");
      ctrl->base_imgsys->rFdInfo_p2Domain.bISPRecalculation = false;
      return false;
    }
    swCropRzInfo.resizeScale.w =
        static_cast<int>(ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.width() *
                         1024 / srcWidth);

    swCropRzInfo.resizeScale.h = static_cast<int>(
        ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.height() * 1024 /
        srcHeight);
  }

  HAL_LLSUD2_IF(m_log_en,
                "swCropRzInfo En(%d), Crop (%d, %d), rto_x1024(%d, %d), "
                "P2 In(%lu, %lu), Src(%d, %d)",
                swCropRzInfo.flagOutResize, swCropRzInfo.resizeOffset.x,
                swCropRzInfo.resizeOffset.y, swCropRzInfo.resizeScale.w,
                swCropRzInfo.resizeScale.h,
                ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.width(),
                ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.height(),
                srcWidth, srcHeight);
  return true;
}

bool FaceMgr::special_case_handling(input_info& in) {
  mtk::isphal::v1_0::IspBlockControl* ctrl = in.ctrl;
  NSCam::FDUtil::InResizeParam& p1CropRzInfo = in.p1CropRzInfo;
  NSCam::FDUtil::WarpParam& warpInfo = in.warpInfo;
  NSCam::FDUtil::OutResizeParam& swCropRzInfo = in.swCropRzInfo;
  // Special case 1
  // MCNR IDI Stage Use F0 Size for FD in TNC Algo
  if ((ctrl->base_imgsys->
         rMapping_Info_with_sys_info.mapping_info.eAction !=
           EAction_Capture) &&
      (ctrl->base_imgsys->tnr_fw_config.scaleIndex ==
       ctrl->base_imgsys->tnr_fw_config.totalScaleNo - 1)) {
    swCropRzInfo.resizeScale.w = 1024;
    swCropRzInfo.resizeScale.h = 1024;
    // Only consider TRAW Resize, how about SW Resize?
  }
  HAL_LLSUD2_IF(m_log_en,
                "Action (%d), Scale Index (%d), MaxScale(%d), "
                "rto_x1024(%d, %d)",
                ctrl->base_imgsys->
                  rMapping_Info_with_sys_info.mapping_info.eAction,
                ctrl->base_imgsys->tnr_fw_config.scaleIndex,
                ctrl->base_imgsys->tnr_fw_config.totalScaleNo,
                swCropRzInfo.resizeScale.w, swCropRzInfo.resizeScale.h);

  // Special case 2
  // 3rd Party Warping
  if (ctrl->base_imgsys->rFdInfo_p2Domain.bAfterWarping) {
    p1CropRzInfo.flagInResize = false;
    warpInfo.flagWarp = false;
  }
  HAL_LLSUD2_IF(m_log_en,
                "Action (%d), Scale Index (%d), MaxScale(%d), "
                "P1CropRz(%d), Warp(%d)",
                ctrl->base_imgsys->
                  rMapping_Info_with_sys_info.mapping_info.eAction,
                ctrl->base_imgsys->tnr_fw_config.scaleIndex,
                ctrl->base_imgsys->tnr_fw_config.totalScaleNo,
                p1CropRzInfo.flagInResize, warpInfo.flagWarp);
  return true;
}

bool FaceMgr::prepare_fd_point(input_info& in) {
  mtk::isphal::v1_0::IspBlockControl* ctrl = in.ctrl;
  int* fd_point = in.fd_point;
  int faceNUM = ctrl->base->rFdInfo.FaceNum;
  int rect_ofst = faceNUM * 0 * FACE_INFO;
  int rect_origin_ofst = faceNUM * 1 * FACE_INFO;
  int leye_ofst = faceNUM * 2 * FACE_INFO;
  int reye_ofst = faceNUM * 3 * FACE_INFO;
  const bool isReProcessResize = ctrl->base->rReProcSizeInfo.isReProcessResize;
  uint32_t rto_x = isReProcessResize
                       ? (ctrl->base->rReProcSizeInfo.sTGoutOrigin.width() /
                          ctrl->base->rCropRzInfo.sTGout.width())
                       : 1;
  uint32_t rto_y = isReProcessResize
                       ? (ctrl->base->rReProcSizeInfo.sTGoutOrigin.height() /
                          ctrl->base->rCropRzInfo.sTGout.height())
                       : 1;
  HAL_LLSUD2_IF(m_log_en, "raw reize en(%d), rto(x = %d, y = %d)",
                isReProcessResize, rto_x, rto_y);
  for (int i = 0; i < faceNUM; i++) {
    // face part
    fd_point[rect_ofst + FACE_INFO * i + 0] =
        ctrl->base->rFdInfo.rect[i][0] / rto_x;  // X, left
    fd_point[rect_ofst + FACE_INFO * i + 1] =
        ctrl->base->rFdInfo.rect[i][1] / rto_y;  // Y, Top
    fd_point[rect_ofst + FACE_INFO * i + 2] =
        ctrl->base->rFdInfo.rect[i][2] / rto_x;  // X, Right
    fd_point[rect_ofst + FACE_INFO * i + 3] =
        ctrl->base->rFdInfo.rect[i][3] / rto_y;  // Y, Bottom

    // face origin part
    fd_point[rect_origin_ofst + FACE_INFO * i + 0] =
        ctrl->base->rFdInfo.rect_origin[i][0] / rto_x;  // X, left
    fd_point[rect_origin_ofst + FACE_INFO * i + 1] =
        ctrl->base->rFdInfo.rect_origin[i][1] / rto_y;  // Y, Top
    fd_point[rect_origin_ofst + FACE_INFO * i + 2] =
        ctrl->base->rFdInfo.rect_origin[i][2] / rto_x;  // X, Right
    fd_point[rect_origin_ofst + FACE_INFO * i + 3] =
        ctrl->base->rFdInfo.rect_origin[i][3] / rto_y;  // Y, Bottom

    // Leye part
    fd_point[leye_ofst + FACE_INFO * i + 0] =
        ctrl->base->rFdInfo.Face_Leye[i][0] / rto_x;  // X, left
    fd_point[leye_ofst + FACE_INFO * i + 1] =
        ctrl->base->rFdInfo.Face_Leye[i][1] / rto_y;  // Y, Top
    fd_point[leye_ofst + FACE_INFO * i + 2] =
        ctrl->base->rFdInfo.Face_Leye[i][2] / rto_x;  // X, Right
    fd_point[leye_ofst + FACE_INFO * i + 3] =
        ctrl->base->rFdInfo.Face_Leye[i][3] / rto_y;  // Y, Bottom

    // Reye part
    fd_point[reye_ofst + FACE_INFO * i + 0] =
        ctrl->base->rFdInfo.Face_Reye[i][0] / rto_x;  // X, left
    fd_point[reye_ofst + FACE_INFO * i + 1] =
        ctrl->base->rFdInfo.Face_Reye[i][1] / rto_y;  // Y, Top
    fd_point[reye_ofst + FACE_INFO * i + 2] =
        ctrl->base->rFdInfo.Face_Reye[i][2] / rto_x;  // X, Right
    fd_point[reye_ofst + FACE_INFO * i + 3] =
        ctrl->base->rFdInfo.Face_Reye[i][3] / rto_y;  // Y, Bottom

    HAL_LLSUD2_IF(
        m_log_en,
        "Face Rect Before Warp(%d), LT(%d, %d), RB(%d, %d)"
        "Face Rect origin Before Warp, LT(%d, %d), RB(%d, %d)",
        i, ctrl->base->rFdInfo.rect[i][0], ctrl->base->rFdInfo.rect[i][1],
        ctrl->base->rFdInfo.rect[i][2], ctrl->base->rFdInfo.rect[i][3],
        ctrl->base->rFdInfo.rect_origin[i][0],
        ctrl->base->rFdInfo.rect_origin[i][1],
        ctrl->base->rFdInfo.rect_origin[i][2],
        ctrl->base->rFdInfo.rect_origin[i][3]);
    HAL_LLSUD2_IF(m_log_en, "Face Leye Before Warp(%d), LT(%d, %d), RB(%d, %d)",
                  i, ctrl->base->rFdInfo.Face_Leye[i][0],
                  ctrl->base->rFdInfo.Face_Leye[i][1],
                  ctrl->base->rFdInfo.Face_Leye[i][2],
                  ctrl->base->rFdInfo.Face_Leye[i][3]);
    HAL_LLSUD2_IF(m_log_en, "Face Reye Before Warp(%d), LT(%d, %d), RB(%d, %d)",
                  i, ctrl->base->rFdInfo.Face_Reye[i][0],
                  ctrl->base->rFdInfo.Face_Reye[i][1],
                  ctrl->base->rFdInfo.Face_Reye[i][2],
                  ctrl->base->rFdInfo.Face_Reye[i][3]);
  }
  return true;
}

bool FaceMgr::pack_output(output_info& out) {
  mtk::isphal::v1_0::IspBlockControl* ctrl = out.ctrl;
  int* fd_point = out.fd_point;
  int faceNUM = ctrl->base->rFdInfo.FaceNum;
  int rect_ofst = faceNUM * 0 * FACE_INFO;
  int rect_origin_ofst = faceNUM * 1 * FACE_INFO;
  int leye_ofst = faceNUM * 2 * FACE_INFO;
  int reye_ofst = faceNUM * 3 * FACE_INFO;
  for (int i = 0; i < faceNUM; i++) {
    // face part
    ctrl->base_imgsys->rFdInfo_p2Domain.rect[i][0] =
        fd_point[rect_ofst + FACE_INFO * i + 0];
    ctrl->base_imgsys->rFdInfo_p2Domain.rect[i][1] =
        fd_point[rect_ofst + FACE_INFO * i + 1];
    ctrl->base_imgsys->rFdInfo_p2Domain.rect[i][2] =
        fd_point[rect_ofst + FACE_INFO * i + 2];
    ctrl->base_imgsys->rFdInfo_p2Domain.rect[i][3] =
        fd_point[rect_ofst + FACE_INFO * i + 3];

    // face origin part
    ctrl->base_imgsys->rFdInfo_p2Domain.rect_origin[i][0] =
        fd_point[rect_origin_ofst + FACE_INFO * i + 0];
    ctrl->base_imgsys->rFdInfo_p2Domain.rect_origin[i][1] =
        fd_point[rect_origin_ofst + FACE_INFO * i + 1];
    ctrl->base_imgsys->rFdInfo_p2Domain.rect_origin[i][2] =
        fd_point[rect_origin_ofst + FACE_INFO * i + 2];
    ctrl->base_imgsys->rFdInfo_p2Domain.rect_origin[i][3] =
        fd_point[rect_origin_ofst + FACE_INFO * i + 3];

    // Leye part
    ctrl->base_imgsys->rFdInfo_p2Domain.Face_Leye[i][0] =
        fd_point[leye_ofst + FACE_INFO * i + 0];
    ctrl->base_imgsys->rFdInfo_p2Domain.Face_Leye[i][1] =
        fd_point[leye_ofst + FACE_INFO * i + 1];
    ctrl->base_imgsys->rFdInfo_p2Domain.Face_Leye[i][2] =
        fd_point[leye_ofst + FACE_INFO * i + 2];
    ctrl->base_imgsys->rFdInfo_p2Domain.Face_Leye[i][3] =
        fd_point[leye_ofst + FACE_INFO * i + 3];

    // Reye part
    ctrl->base_imgsys->rFdInfo_p2Domain.Face_Reye[i][0] =
        fd_point[reye_ofst + FACE_INFO * i + 0];
    ctrl->base_imgsys->rFdInfo_p2Domain.Face_Reye[i][1] =
        fd_point[reye_ofst + FACE_INFO * i + 1];
    ctrl->base_imgsys->rFdInfo_p2Domain.Face_Reye[i][2] =
        fd_point[reye_ofst + FACE_INFO * i + 2];
    ctrl->base_imgsys->rFdInfo_p2Domain.Face_Reye[i][3] =
        fd_point[reye_ofst + FACE_INFO * i + 3];

    HAL_LLSUD2_IF(m_log_en,
                  "Face Rect After Warp(%d), LT(%d, %d), RB(%d, %d)"
                  "Face Origin Rect After Warp, LT(%d, %d), RB(%d, %d)",
                  i, ctrl->base_imgsys->rFdInfo_p2Domain.rect[i][0],
                  ctrl->base_imgsys->rFdInfo_p2Domain.rect[i][1],
                  ctrl->base_imgsys->rFdInfo_p2Domain.rect[i][2],
                  ctrl->base_imgsys->rFdInfo_p2Domain.rect[i][3],
                  ctrl->base_imgsys->rFdInfo_p2Domain.rect_origin[i][0],
                  ctrl->base_imgsys->rFdInfo_p2Domain.rect_origin[i][1],
                  ctrl->base_imgsys->rFdInfo_p2Domain.rect_origin[i][2],
                  ctrl->base_imgsys->rFdInfo_p2Domain.rect_origin[i][3]);
    HAL_LLSUD2_IF(m_log_en, "Face Leye After Warp(%d), LT(%d, %d), RB(%d, %d)",
                  i, ctrl->base_imgsys->rFdInfo_p2Domain.Face_Leye[i][0],
                  ctrl->base_imgsys->rFdInfo_p2Domain.Face_Leye[i][1],
                  ctrl->base_imgsys->rFdInfo_p2Domain.Face_Leye[i][2],
                  ctrl->base_imgsys->rFdInfo_p2Domain.Face_Leye[i][3]);
    HAL_LLSUD2_IF(m_log_en, "Face Reye After Warp(%d), LT(%d, %d), RB(%d, %d)",
                  i, ctrl->base_imgsys->rFdInfo_p2Domain.Face_Reye[i][0],
                  ctrl->base_imgsys->rFdInfo_p2Domain.Face_Reye[i][1],
                  ctrl->base_imgsys->rFdInfo_p2Domain.Face_Reye[i][2],
                  ctrl->base_imgsys->rFdInfo_p2Domain.Face_Reye[i][3]);
  }
  return true;
}

}  // namespace NSIspTuning
