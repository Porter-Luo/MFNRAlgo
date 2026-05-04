/*
 * Copyright (C) 2019 MediaTek Inc.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef HW_AIE_2_0_HARDWARE_V4L2_CAM_FDVT_V4L2_H_
#define HW_AIE_2_0_HARDWARE_V4L2_CAM_FDVT_V4L2_H_

#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <linux/media.h>
#include <linux/v4l2-common.h>
#include <linux/v4l2-controls.h>
#include <linux/v4l2-mediabus.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/time.h>
#include <sys/types.h>

typedef uint16_t MUINT16;
typedef int16_t MINT16;

#define MATCH_NAME_STR_SIZE_MAX 64

// Detection error code
#define S_Detection_OK 0x0000
#define E_Detection_NEED_OVER_WRITE 0x0001
#define E_Detection_NULL_OBJECT 0x0002
#define E_Detection_WRONG_STATE 0x0003
#define E_Detection_WRONG_CMD_ID 0x0004
#define E_Detection_WRONG_CMD_PARAM 0x0005
#define E_Detection_Driver_Fail 0x0010

#define MAX_FACE_NUM 1024
#define RLT_NUM 48
#define GENDER_OUT 32

struct FdDrv_init_struct {
  unsigned int src_max_width;
  unsigned int src_max_height;
  unsigned int src_pyramid_width;
  unsigned int src_pyramid_height;
  unsigned int feature_threshold;
};

typedef struct FDVT_V_ROI {
  unsigned int x1;
  unsigned int y1;
  unsigned int x2;
  unsigned int y2;
} FDVT_V_ROI;

typedef struct FDVT_V_PADDING {
  unsigned int left;
  unsigned int right;
  unsigned int down;
  unsigned int up;
} FDVT_V_PADDING;

typedef struct {
  unsigned int fd_mode;
  unsigned int src_img_fmt;
  unsigned int src_img_width;
  unsigned int src_img_height;
  unsigned int src_img_stride;
  unsigned int input_rotate_degree;
  int en_roi;
  FDVT_V_ROI src_roi;
  int en_padding;
  FDVT_V_PADDING src_padding;
  int plane0Fd;
  int plane1Fd;

  unsigned int FDVT_RSCON_BASE_ADR;
  unsigned int FDVT_YUV2RGBCON_BASE_ADR;
  unsigned int FDVT_FD_CON_BASE_ADR;
  unsigned int FDVT_FD_POSE_CON_BASE_ADR;
} FdDrv_input_struct;

struct FDRESULT {
  MUINT16 anchor_x0[MAX_FACE_NUM];
  MUINT16 anchor_x1[MAX_FACE_NUM];
  MUINT16 anchor_y0[MAX_FACE_NUM];
  MUINT16 anchor_y1[MAX_FACE_NUM];
  MUINT16 landmark_x0[MAX_FACE_NUM];
  MUINT16 landmark_x1[MAX_FACE_NUM];
  MUINT16 landmark_x2[MAX_FACE_NUM];
  MUINT16 landmark_x3[MAX_FACE_NUM];
  MUINT16 landmark_x4[MAX_FACE_NUM];
  MUINT16 landmark_x5[MAX_FACE_NUM];
  MUINT16 landmark_x6[MAX_FACE_NUM];
  MUINT16 landmark_y0[MAX_FACE_NUM];
  MUINT16 landmark_y1[MAX_FACE_NUM];
  MUINT16 landmark_y2[MAX_FACE_NUM];
  MUINT16 landmark_y3[MAX_FACE_NUM];
  MUINT16 landmark_y4[MAX_FACE_NUM];
  MUINT16 landmark_y5[MAX_FACE_NUM];
  MUINT16 landmark_y6[MAX_FACE_NUM];
  MINT16 anchor_score[MAX_FACE_NUM];
  MINT16 landmark_score0[MAX_FACE_NUM];
  MINT16 landmark_score1[MAX_FACE_NUM];
  MINT16 landmark_score2[MAX_FACE_NUM];
  MINT16 landmark_score3[MAX_FACE_NUM];
  MINT16 landmark_score4[MAX_FACE_NUM];
  MINT16 landmark_score5[MAX_FACE_NUM];
  MINT16 landmark_score6[MAX_FACE_NUM];

  MINT16 rip_landmark_score0[MAX_FACE_NUM];
  MINT16 rip_landmark_score1[MAX_FACE_NUM];
  MINT16 rip_landmark_score2[MAX_FACE_NUM];
  MINT16 rip_landmark_score3[MAX_FACE_NUM];
  MINT16 rip_landmark_score4[MAX_FACE_NUM];
  MINT16 rip_landmark_score5[MAX_FACE_NUM];
  MINT16 rip_landmark_score6[MAX_FACE_NUM];

  MINT16 rop_landmark_score0[MAX_FACE_NUM];
  MINT16 rop_landmark_score1[MAX_FACE_NUM];
  MINT16 rop_landmark_score2[MAX_FACE_NUM];
  MUINT16 face_result_index[MAX_FACE_NUM];
  MUINT16 anchor_index[MAX_FACE_NUM];
  unsigned int fd_partial_result;
};

struct RACERESULT {
  MINT16 RESULT[4][64];  // RESULT[Channel][Feature]
};

struct GENDERRESULT {
  MINT16 RESULT[2][64];  // RESULT[Channel][Feature]
};

struct RIPRESULT {
  MINT16 RESULT[7][64];  // RESULT[Channel][Feature]
};

struct ROPRESULT {
  MINT16 RESULT[3][64];  // RESULT[Channel][Feature]
};

struct MERGED_RACERESULT {
  MINT16 RESULT[4];  // RESULT[Feature]
};

struct MERGED_GENDERRESULT {
  MINT16 RESULT[2];  // RESULT[Feature]
};

struct MERGED_AGERESULT {
  MINT16 RESULT[2];  // RESULT[Feature]
};

struct MERGED_IS_INDIANRESULT {
  MINT16 RESULT[2];  // RESULT[Feature]
};

struct MERGED_RIPRESULT {
  MINT16 RESULT[7];  // RESULT[Feature]
};

struct MERGED_ROPRESULT {
  MINT16 RESULT[3];  // RESULT[Feature]
};

struct FD_V_RESULT {
  struct FDRESULT PYRAMID0_RESULT;
  struct FDRESULT PYRAMID1_RESULT;
  struct FDRESULT PYRAMID2_RESULT;
  MUINT16 FD_TOTAL_NUM;
};

struct ATTRIBUTE_V_RESULT {
  struct GENDERRESULT GENDER_RESULT;
  struct RACERESULT RACE_RESULT;
  struct MERGED_AGERESULT MERGED_AGE_RESULT;
  struct MERGED_GENDERRESULT MERGED_GENDER_RESULT;
  struct MERGED_IS_INDIANRESULT MERGED_IS_INDIAN_RESULT;
  struct MERGED_RACERESULT MERGED_RACE_RESULT;
};

struct POSE_V_RESULT {
  struct RIPRESULT RIP_RESULT;
  struct ROPRESULT ROP_RESULT;
  struct MERGED_RIPRESULT MERGED_RIP_RESULT;
  struct MERGED_ROPRESULT MERGED_ROP_RESULT;
};

typedef struct {
  unsigned int FD_MODE;
  unsigned int SRC_IMG_FMT;
  MUINT16 SRC_IMG_WIDTH;
  MUINT16 SRC_IMG_HEIGHT;
  MUINT16 SRC_IMG_STRIDE;  // AIE2.0
  unsigned int INPUT_ROTATE_DEGREE;
  int enROI;                   // AIE2.0
  FDVT_V_ROI src_roi;          // AIE2.0
  int enPadding;               // AIE2.0
  FDVT_V_PADDING src_padding;  // AIE2.0
  unsigned int source_img_address;
  unsigned int source_img_address_UV;
  unsigned int Fd_version;
  unsigned int Attr_version;
  unsigned int Pose_version;
  struct FD_V_RESULT FDOUTPUT;
  struct ATTRIBUTE_V_RESULT ATTRIBUTEOUTPUT;
  struct POSE_V_RESULT POSEOUTPUT;
} FdDrv_output_struct;

int FDVT_OpenDriver(FdDrv_init_struct* FdDrv_init);
int FDVT_CloseDriver();
int FDVT_Enque(FdDrv_input_struct* FdDrv_input);
int FDVT_Deque(FdDrv_output_struct** FdDrv_output);
int FDVT_Poll();

#endif  // HW_AIE_2_0_HARDWARE_V4L2_CAM_FDVT_V4L2_H_
