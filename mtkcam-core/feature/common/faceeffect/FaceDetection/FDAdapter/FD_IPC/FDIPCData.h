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

#ifndef FEATURE_COMMON_FACEEFFECT_FACEDETECTION_FDADAPTER_FD_IPC_FDIPCDATA_H_
#define FEATURE_COMMON_FACEEFFECT_FACEDETECTION_FDADAPTER_FD_IPC_FDIPCDATA_H_

#include <stdio.h>
#include <faces.h>
#include <MTKDetection.h>
#include <IPCCommon.h>
#include <memory>


#define MAX_FACE_NUM          (15)
#define FD_SCALE_NUM             (14)
#define CAMERA_FD_MAX_NO         (1024)
#define MAX_FACE_SEL_NUM         (CAMERA_FD_MAX_NO+2)


namespace NSCam {
namespace FD {
namespace IPC {

using ipc::wrapper::ShmMemBase;

struct FDOptions_IPC {
  /* data */
  FDVT_OPERATION_MODE_ENUM fd_state;
  FACEDETECT_GSENSOR_DIRECTION direction;
  // by frame set how many scales should GFD do detection
  MINT32 fd_scale_count;
  // by frame set which scale should GFD start detection
  MINT32 fd_scale_start_position;
  MINT32 gfd_fast_mode;
  MBOOL ae_stable;
  MBOOL af_stable;
  MUINT8 LV;
  MINT32 curr_gtype;
  MINT32 inputPlaneCount;
  // for HAL to decide whether calling HW & phase2 or not.
  MBOOL doPhase2;
  MBOOL doGender;
  MBOOL doPose;
  // FDversion >= 52, HW support detect face in ROI
  MBOOL doROIFD;
  MINT32 ROIFDinfo[8] = {0};
  MUINT8 pyramid_num;
  MUINT16 pyramid_size;

  MUINT8 imageBuffer[640 * 640 * 3 / 2] = {0};

  FDVT_OPERATION_MODE_ENUM ForceFDMode;
  MUINT16 YUVstsHratio;
  MUINT16 YUVstsWratio;
  MUINT16 startW;
  MUINT16 startH;
  MUINT8 model_version;
  MUINT8 DynamicLandmarkCnt;
  // the id of maincam, -1 means turn off multi-cam usage
  MINT8  MainCamID;
  // the fov of main cam, for multi-cam usage
  MUINT8 MainCamFov;
  // 0~100, 100x of the main cam fov percentage [W, H] after cropping
  MUINT8 MainCamFOVRatio[2];
  // 0~100, 100x of the this cam fov percentage [W, H] after cropping
  MUINT8 ThisCamFOVRatio[2];
  // the size of face in main cam, 0 means no face in main cam
  MUINT16 MainCamFaceSize;
  // -1: no touch, >=0: touched face id
  MINT32 TouchID;
  // magic number for frame sync. (from MW)
  MINT32 magicNo;

  void copyFrom(const FdOptions* options,
                MUINT32 fdW,
                MUINT32 fdH);
  void copyTo(FdOptions* options) const;

  FDOptions_IPC() {
    TouchID = -1;                    // default value
    DynamicLandmarkCnt = 0;
    startW = 0;                        // initialize padding width
    startH = 0;                        // initialize padding height
    MainCamID = -1;
    MainCamFov = 80;
    MainCamFaceSize = 0;
    MainCamFOVRatio[0] = 100;
    MainCamFOVRatio[1] = 100;
    ThisCamFOVRatio[0] = 100;
    ThisCamFOVRatio[1] = 100;
    magicNo = 0;
    YUVstsHratio = 0;
    YUVstsWratio = 0;
    fd_scale_count = 0;
    fd_scale_start_position = 0;
    gfd_fast_mode = 0;
    LV = 0;
    curr_gtype = 0;
    inputPlaneCount = 0;
    pyramid_num = 3;
    pyramid_size = 640;
    model_version = 0;
    fd_state = FDVT_IDLE_MODE;
    ForceFDMode = FDVT_IDLE_MODE;
    direction = FACEDETECT_GSENSOR_DIRECTION_0;
    ae_stable = false;
    af_stable = false;
    doPhase2 = false;
    doGender = false;
    doPose = false;
    doROIFD = false;
  }
};

struct fd_cal_struct_ipc {
  kal_uint32 inputPlaneCount;
  union{
    kal_uint8 *srcbuffer_phyical_addr_plane1;
    MTEE_INT64 TEMP64_2;
  };
  union{
    kal_uint8 *srcbuffer_phyical_addr_plane2;
    MTEE_INT64 TEMP64_3;
  };
  union{
    kal_uint8 *srcbuffer_phyical_addr_plane3;
    MTEE_INT64 TEMP64_4;
  };
  // Current feature index for learning data
  kal_uint8 current_feature_index;

  // FD50     -- FD_MAX_FACE_NUM (merged: 15)
  // other    -- MAX_FACE_SEL_NUM (without merge: 1024)
  // Record the reliability value for each face bin
  kal_uint32 face_reliabiliy_value[MAX_FACE_SEL_NUM];
  // Record the detected result type for each face bin
  // (GFD_RST_TYPE, LFD_RST_TYPE, COLOR_COMP_RST_TYPE)
  face_result_enum result_type[MAX_FACE_SEL_NUM];
  // Position of the faces candidates
  kal_int32 face_candi_pos_x0[MAX_FACE_SEL_NUM];
  kal_int32 face_candi_pos_y0[MAX_FACE_SEL_NUM];
  kal_int32 face_candi_pos_x1[MAX_FACE_SEL_NUM];
  kal_int32 face_candi_pos_y1[MAX_FACE_SEL_NUM];
  // Record used feature set index for each face bin
  kal_uint8 face_feature_set_index[MAX_FACE_SEL_NUM];

  kal_uint8 rip_dir[MAX_FACE_SEL_NUM];            // keep rip_dir
  kal_uint8 rop_dir[MAX_FACE_SEL_NUM];            // keep rop_dir


  // [fld_***_**]
  //  - FD50: pass dlfld result from VPU
  //  - FD51: not used
  //  - FD52: pass pose cv from AIE
  kal_int32 fld_leye_x0[MAX_FACE_SEL_NUM];  // FD52: rip[0] from AIE2.0;
  kal_int32 fld_leye_y0[MAX_FACE_SEL_NUM];  // FD52: rip[1] from AIE2.0;
  kal_int32 fld_leye_x1[MAX_FACE_SEL_NUM];  // FD52: rip[2] from AIE2.0;
  kal_int32 fld_leye_y1[MAX_FACE_SEL_NUM];  // FD52: rip[3] from AIE2.0;
  kal_int32 fld_reye_x0[MAX_FACE_SEL_NUM];  // FD52: rip[4] from AIE2.0;
  kal_int32 fld_reye_y0[MAX_FACE_SEL_NUM];  // FD52: rip[5] from AIE2.0;
  kal_int32 fld_reye_x1[MAX_FACE_SEL_NUM];  // FD52: rip[6] from AIE2.0;
  kal_int32 fld_reye_y1[MAX_FACE_SEL_NUM];  // FD52: rop[0] from AIE2.0;
  kal_int32 fld_nose_x[MAX_FACE_SEL_NUM];   // FD52: rop[1] from AIE2.0;
  kal_int32 fld_nose_y[MAX_FACE_SEL_NUM];   // FD52: rop[2] from AIE2.0;
  // Record if need to display for each face bin
  kal_bool  display_flag[MAX_FACE_SEL_NUM];

  void copyFrom(const std::shared_ptr<fd_cal_struct> cal);
  void copyFrom(const fd_cal_struct* cal);
  void copyTo(std::shared_ptr<fd_cal_struct> cal) const;
  void copyTo(fd_cal_struct* cal) const;
};


struct InitData : public ShmMemBase {
  MTKFDFTInitInfo initInfo;
};


struct PreHwData : public ShmMemBase {
  /* data */
  NSCam::FD::IPC::FDOptions_IPC fdOps;
  NSCam::FD::IPC::fd_cal_struct_ipc fdCal;
};

struct PreAttrData : public ShmMemBase {
  NSCam::FD::IPC::FDOptions_IPC fdOps;
  NSCam::FD::IPC::fd_cal_struct_ipc fdCal;
  bool isSecureFD;
  int32_t gammaCtrl[193];
  uint16_t workbufList[MAX_CROP_NUM][8];
  int patchSize[MAX_CROP_NUM];
  int AIEAttrTask[MAX_AIE_ATTR_TYPE];
  unsigned char todoList[MAX_AIE_ATTR_TYPE][MAX_CROP_NUM];
  unsigned char bufStatus[MAX_AIE_ATTR_TYPE][MAX_CROP_NUM];
};

struct JoinPhaseData : public ShmMemBase {
  unsigned char bufStatus[MAX_CROP_NUM];
  int16_t mgender_FM[MAX_CROP_NUM][MAX_AIE2_ATT_LEN];
  int idx_attr;
};

struct ResultData : public ShmMemBase {
  MtkCameraFaceMetadata faceMetaUI;
  MtkCameraFaceMetadata faceMeta3A;
  result buf[MAX_FACE_NUM];
  MUINT32 FDhw_W;
  MUINT32 FDhw_H;
};

struct FldMainRoiData : public ShmMemBase {
  uint16_t mFLDWorkbuf[MAX_CROP_NUM][6];
  int nFld = 0;
};

struct FldJoinPhaseData : public ShmMemBase {
  int16_t mFLDResultbuf[MAX_CROP_NUM][MAX_FLD_LEN];
  int nFld = 0;
};

}  // namespace IPC
}  // namespace FD
}  // namespace NSCam

#endif  // FEATURE_COMMON_FACEEFFECT_FACEDETECTION_FDADAPTER_FD_IPC_FDIPCDATA_H_
