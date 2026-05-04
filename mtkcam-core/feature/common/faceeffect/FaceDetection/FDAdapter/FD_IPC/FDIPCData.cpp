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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#include "feature/common/faceeffect/FaceDetection/FDAdapter/FD_IPC/FDIPCData.h"
#include <cstring>
#include <memory>

namespace NSCam {
namespace FD {
namespace IPC {

void FDOptions_IPC::copyFrom(
    const FdOptions* options,
    MUINT32 fdW,
    MUINT32 fdH
) {
  fd_state = options->fd_state;
  direction = options->direction;
  fd_scale_start_position = options->fd_scale_start_position;
  gfd_fast_mode = options->gfd_fast_mode;
  ae_stable = options->ae_stable;
  LV = options->LV;
  curr_gtype = options->curr_gtype;
  inputPlaneCount = options->inputPlaneCount;
  doPhase2 = options->doPhase2;
  doGender = options->doGender;
  doPose = options->doPose;
  doROIFD = options->doROIFD;
  for (int i = 0; i < 8; ++i) {
    ROIFDinfo[i] = options->ROIFDinfo[i];
  }
  pyramid_num = options->pyramid_num;
  pyramid_size = options->pyramid_size;
  // copy image buffer
  for (int i = 0; i < fdW * fdH * 3 / 2; ++i) {
    imageBuffer[i] = *(options->ImageBufferY + i);
  }
  ForceFDMode = options->ForceFDMode;
  YUVstsHratio = options->YUVstsHratio;
  YUVstsWratio = options->YUVstsWratio;
  startW = options->startW;
  startH = options->startH;
  model_version = options->model_version;
  DynamicLandmarkCnt = options->DynamicLandmarkCnt;
  MainCamID = options->MainCamID;
  MainCamFov = options->MainCamFov;
  for (int i = 0; i < 2; ++i) {
    MainCamFOVRatio[i] = options->MainCamFOVRatio[i];
    ThisCamFOVRatio[i] = options->ThisCamFOVRatio[i];
  }
  MainCamFaceSize = options->MainCamFaceSize;
  TouchID = options->TouchID;
  magicNo = options->magicNo;
}


void FDOptions_IPC::copyTo(
    FdOptions* options
) const {
  options->fd_state = fd_state;
  options->direction = direction;
  options->fd_scale_start_position = fd_scale_start_position;
  options->gfd_fast_mode = gfd_fast_mode;
  options->ae_stable = ae_stable;
  options->LV = LV;
  options->curr_gtype = curr_gtype;
  options->inputPlaneCount = inputPlaneCount;
  options->doPhase2 = doPhase2;
  options->doGender = doGender;
  options->doPose = doPose;
  options->doROIFD = doROIFD;
  for (int i = 0; i < 8; ++i) {
    options->ROIFDinfo[i] = ROIFDinfo[i];
  }
  options->pyramid_num = pyramid_num;
  options->pyramid_size = pyramid_size;
  options->ForceFDMode = ForceFDMode;
  options->YUVstsHratio = YUVstsHratio;
  options->YUVstsWratio = YUVstsWratio;
  options->startW = startW;
  options->startH = startH;
  options->model_version = model_version;
  options->DynamicLandmarkCnt = DynamicLandmarkCnt;
  options->MainCamID = MainCamID;
  options->MainCamFov = MainCamFov;
  for (int i = 0; i < 2; ++i) {
    options->MainCamFOVRatio[i] = MainCamFOVRatio[i];
    options->ThisCamFOVRatio[i] = ThisCamFOVRatio[i];
  }
  options->MainCamFaceSize = MainCamFaceSize;
  options->TouchID = TouchID;
  options->magicNo = magicNo;
}


void fd_cal_struct_ipc::copyFrom(const fd_cal_struct* cal) {
  current_feature_index = cal->current_feature_index;
  srcbuffer_phyical_addr_plane1 = cal->srcbuffer_phyical_addr_plane1;
  srcbuffer_phyical_addr_plane2 = cal->srcbuffer_phyical_addr_plane2;
  srcbuffer_phyical_addr_plane3 = cal->srcbuffer_phyical_addr_plane3;
  for (int i = 0; i < MAX_FACE_SEL_NUM; ++i) {
    display_flag[i] = cal->display_flag[i];
    face_reliabiliy_value[i] = cal->face_reliabiliy_value[i];
    result_type[i] = cal->result_type[i];
    face_feature_set_index[i] = cal->face_feature_set_index[i];
    rip_dir[i] = cal->rip_dir[i];
    rop_dir[i] = cal->rop_dir[i];
    face_candi_pos_x0[i] = cal->face_candi_pos_x0[i];
    face_candi_pos_y0[i] = cal->face_candi_pos_y0[i];
    face_candi_pos_x1[i] = cal->face_candi_pos_x1[i];
    face_candi_pos_y1[i] = cal->face_candi_pos_y1[i];
    fld_leye_x0[i] = cal->fld_leye_x0[i];
    fld_leye_y0[i] = cal->fld_leye_y0[i];
    fld_leye_x1[i] = cal->fld_leye_x1[i];
    fld_leye_y1[i] = cal->fld_leye_y1[i];
    fld_reye_x0[i] = cal->fld_reye_x0[i];
    fld_reye_y0[i] = cal->fld_reye_y0[i];
    fld_reye_x1[i] = cal->fld_reye_x1[i];
    fld_reye_y1[i] = cal->fld_reye_y1[i];
    fld_nose_x[i] = cal->fld_nose_x[i];
    fld_nose_y[i] = cal->fld_nose_y[i];
  }
}

void fd_cal_struct_ipc::copyFrom(const std::shared_ptr<fd_cal_struct> cal) {
  copyFrom(cal.get());
}


void fd_cal_struct_ipc::copyTo(fd_cal_struct* cal) const {
  cal->current_feature_index = current_feature_index;
  cal->srcbuffer_phyical_addr_plane1 = srcbuffer_phyical_addr_plane1;
  cal->srcbuffer_phyical_addr_plane2 = srcbuffer_phyical_addr_plane2;
  cal->srcbuffer_phyical_addr_plane3 = srcbuffer_phyical_addr_plane3;

  for (int i = 0; i < MAX_FACE_SEL_NUM; ++i) {
    cal->display_flag[i] = display_flag[i];
    cal->face_reliabiliy_value[i] = face_reliabiliy_value[i];
    cal->result_type[i] = result_type[i];
    cal->face_feature_set_index[i] = face_feature_set_index[i];
    cal->rip_dir[i] = rip_dir[i];
    cal->rop_dir[i] = rop_dir[i];
    cal->face_candi_pos_x0[i] = face_candi_pos_x0[i];
    cal->face_candi_pos_y0[i] = face_candi_pos_y0[i];
    cal->face_candi_pos_x1[i] = face_candi_pos_x1[i];
    cal->face_candi_pos_y1[i] = face_candi_pos_y1[i];
    cal->fld_leye_x0[i] = fld_leye_x0[i];
    cal->fld_leye_y0[i] = fld_leye_y0[i];
    cal->fld_leye_x1[i] = fld_leye_x1[i];
    cal->fld_leye_y1[i] = fld_leye_y1[i];
    cal->fld_reye_x0[i] = fld_reye_x0[i];
    cal->fld_reye_y0[i] = fld_reye_y0[i];
    cal->fld_reye_x1[i] = fld_reye_x1[i];
    cal->fld_reye_y1[i] = fld_reye_y1[i];
    cal->fld_nose_x[i] = fld_nose_x[i];
    cal->fld_nose_y[i] = fld_nose_y[i];
  }
}

void fd_cal_struct_ipc::copyTo(std::shared_ptr<fd_cal_struct> cal) const {
  copyTo(cal.get());
}

}  // namespace IPC
}  // namespace FD
}  // namespace NSCam
