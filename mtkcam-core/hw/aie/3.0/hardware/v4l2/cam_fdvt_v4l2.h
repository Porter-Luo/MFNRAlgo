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

#ifndef HW_AIE_3_0_HARDWARE_V4L2_CAM_FDVT_V4L2_H_
#define HW_AIE_3_0_HARDWARE_V4L2_CAM_FDVT_V4L2_H_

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
#define FLD_MAX_LANDMARK 32
#define FLD_CUR_LANDMARK 11

// Detection error code
#define S_Detection_OK 0x0000
#define E_Init_Open_Fail -1
#define E_Init_Set_Fail -2
#define E_Init_Param_Fail -3
#define E_Init_Config_Fail -4
#define E_Init_Model_Fail -5

#define MAX_FACE_NUM 1024
#define RLT_NUM 48
#define GENDER_OUT 32
#define FLD_MAX_INPUT 15
#define FLD_OUTSIZE 1680

enum FLDROP { NORMAL = 0, RIGHT = 1, LEFT = 2 };
enum FLDRIP { FLD_0 = 0, FLD_1 = 1, FLD_2 = 2, FLD_3 = 3, FLD_4 = 4,
              FLD_5 = 5, FLD_6 = 6, FLD_7 = 7, FLD_8 = 8, FLD_9 = 9,
              FLD_10 = 10, FLD_11 = 11};


struct FdDrv_init_struct {
  unsigned int src_max_width;
  unsigned int src_max_height;
  unsigned int src_pyramid_width;
  unsigned int src_pyramid_height;
  unsigned int feature_threshold;
  unsigned int is_secure;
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

struct mtk_aie_init_para {
  signed int feature_threshold;   // 16-bit
  unsigned int is_secure;
  unsigned int sec_mem_type;
  unsigned int max_img_width;
  unsigned int max_img_height;
  unsigned int pyramid_width;
  unsigned int pyramid_height;
};

struct FLD_V_CROP_RIP_ROP{
  FDVT_V_ROI fld_in_crop;
  FLDRIP fld_in_rip;
  FLDROP fld_in_rop;
};

struct FLD_LANDMARK{
  MUINT16 x;
  MUINT16 y;
};

struct FLD_V_RESULT{
  struct FLD_LANDMARK fld_landmark[FLD_MAX_LANDMARK];
  MINT16 fld_out_rip;
  MINT16 fld_out_rop;
  MUINT16 confidence;
  MINT16 blinkscore;
};

typedef struct {
  unsigned int fd_mode;
  unsigned int src_img_fmt;
  unsigned int src_img_width;
  unsigned int src_img_height;
  unsigned int src_img_stride;
  unsigned int pyramid_base_width;
  unsigned int pyramid_base_height;
  unsigned int number_of_pyramid;
  unsigned int input_rotate_degree;
  int en_roi;
  FDVT_V_ROI src_roi;
  int en_padding;
  FDVT_V_PADDING src_padding;
  unsigned int freq_level;
  unsigned int fld_face_num;
  struct FLD_V_CROP_RIP_ROP fld_input[FLD_MAX_INPUT];
} FdDrv_input_struct;

struct FD_V_RESULT {
  MUINT16 FD_PYRAMID0_NUM __attribute__((aligned(32)));
  MUINT16 FD_PYRAMID1_NUM __attribute__((aligned(32)));
  MUINT16 FD_PYRAMID2_NUM __attribute__((aligned(32)));
  MUINT16 FD_TOTAL_NUM __attribute__((aligned(32)));
  unsigned char RPN31_RLT[MAX_FACE_NUM][RLT_NUM] __attribute__((aligned(32)));
  unsigned char RPN63_RLT[MAX_FACE_NUM][RLT_NUM] __attribute__((aligned(32)));
  unsigned char RPN95_RLT[MAX_FACE_NUM][RLT_NUM] __attribute__((aligned(32)));
};

struct ATTRIBUTE_V_RESULT {
  unsigned char RPN17_RLT[GENDER_OUT] __attribute__((aligned(32)));
  unsigned char RPN20_RLT[GENDER_OUT] __attribute__((aligned(32)));
  unsigned char RPN22_RLT[GENDER_OUT] __attribute__((aligned(32)));
  unsigned char RPN25_RLT[GENDER_OUT] __attribute__((aligned(32)));
};

typedef struct {
  unsigned int FD_MODE __attribute__((aligned(32)));
  unsigned int SRC_IMG_FMT __attribute__((aligned(32)));
  MUINT16 SRC_IMG_WIDTH __attribute__((aligned(32)));
  MUINT16 SRC_IMG_HEIGHT __attribute__((aligned(32)));
  MUINT16 SRC_IMG_STRIDE __attribute__((aligned(32)));
  unsigned int pyramid_base_width __attribute__((aligned(32)));
  unsigned int pyramid_base_height __attribute__((aligned(32)));
  unsigned int number_of_pyramid __attribute__((aligned(32)));
  unsigned int INPUT_ROTATE_DEGREE __attribute__((aligned(32)));
  int enROI __attribute__((aligned(32)));
  FDVT_V_ROI src_roi __attribute__((aligned(32)));
  int enPadding __attribute__((aligned(32)));
  FDVT_V_PADDING src_padding __attribute__((aligned(32)));
  unsigned int freq_level __attribute__((aligned(32)));
  unsigned int source_img_address __attribute__((aligned(32)));
  unsigned int source_img_address_UV __attribute__((aligned(32)));
  unsigned int Fd_version __attribute__((aligned(32)));
  unsigned int Attr_version __attribute__((aligned(32)));
  unsigned int Pose_version __attribute__((aligned(32)));
  struct FD_V_RESULT FDOUTPUT __attribute__((aligned(32)));
  struct ATTRIBUTE_V_RESULT ATTRIBUTEOUTPUT __attribute__((aligned(32)));
  unsigned int fld_face_num __attribute__((aligned(32)));
  struct FLD_V_CROP_RIP_ROP fld_input[FLD_MAX_INPUT] \
    __attribute__((aligned(32)));

    /* fld output buf */
  unsigned char fld_raw_out[FLD_OUTSIZE] __attribute__((aligned(32)));

  /* fld output parsing data */
  struct FLD_V_RESULT fld_output[FLD_MAX_INPUT] __attribute__((aligned(32)));
} FdDrv_output_struct;

int FDVT_OpenDriver(FdDrv_init_struct* FdDrv_init, unsigned int* fd_version,
                    unsigned int* attr_version, unsigned int* fld_version,
                    MUINT16* landmark_count);
int FDVT_CloseDriver();
int FDVT_Enque(FdDrv_input_struct* FdDrv_input, int plane0Fd, int plane1Fd);
int FDVT_Deque(FdDrv_output_struct** FdDrv_output);
int FDVT_Poll();

#endif  // HW_AIE_3_0_HARDWARE_V4L2_CAM_FDVT_V4L2_H_
