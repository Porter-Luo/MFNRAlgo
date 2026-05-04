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

#ifndef HW_DPE_ISP7SP_DPECOMMON_V30_H_
#define HW_DPE_ISP7SP_DPECOMMON_V30_H_


#include <mtkcam-interfaces/def/common.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>




#ifndef ATRACE_TAG
#define ATRACE_TAG                              ATRACE_TAG_CAMERA
#endif
//
#include <utils/Trace.h>
#define DRV_TRACE_NAME_LENGTH                   32
#define DRV_TRACE_CALL()                        ATRACE_CALL()
#define DRV_TRACE_NAME(name)                    ATRACE_NAME(name)
#define DRV_TRACE_INT(name, value)              ATRACE_INT(name, value)
#define DRV_TRACE_BEGIN(name)                   ATRACE_BEGIN(name)
#define DRV_TRACE_END()                         ATRACE_END()
#define DRV_TRACE_ASYNC_BEGIN(name, cookie)     ATRACE_ASYNC_BEGIN(name, cookie)
#define DRV_TRACE_ASYNC_END(name, cookie)       ATRACE_ASYNC_END(name, cookie)
#define DRV_TRACE_FMT_BEGIN(fmt, arg...)                    \
  do {                                                       \
    if (ATRACE_ENABLED()) {                                  \
      char buf[DRV_TRACE_NAME_LENGTH];                    \
      snprintf(buf, DRV_TRACE_NAME_LENGTH, fmt, ##arg);   \
      DRV_TRACE_BEGIN(buf);                               \
    }                                                       \
  }while(0)
#define DRV_TRACE_FMT_END()                     DRV_TRACE_END()

#define DPE_MAX_FRAME_NUM 4
#define MAX_FACE_NUM 1024

/******************************************************************************
 *
 ******************************************************************************/


namespace NSCam {
namespace NSIoPipe {

enum DPE_SUB_ENGINE_ID {
  eDPE = 0,
  eDPE_ENGINE_MAX
};

enum DPE_MODE {
  MODE_DVS_DVP_BOTH = 0,
  DPE_MODE_DVS_ONLY,
  MODE_MODE_DVP_ONLY
};

enum DPE_MAINEYE_SELET {
  LEFT = 0,
  DPE_RIGHT = 1
};


// enum DPEFORMAT {

// };

enum DPEDMAPort {
    DMA_DPE_NONE = 0,
    DMA_DPE_NUM
};

struct EGNBufInfo {
    DPEDMAPort  dmaport;
    MINT32      memID;      //  memory ID
    MUINTPTR    u4BufVA;    //  Vir Address of pool
    MUINTPTR    u4BufPA;    //  Phy Address of pool
    MUINT32     u4BufSize;  //  Per buffer size
    MUINT32     u4Stride;   //  Buffer Stride
    MUINT32     width;
    MUINT32     height;
        EGNBufInfo()
        : dmaport(DMA_DPE_NONE)
        , memID(0)
        , u4BufVA(0)
        , u4BufPA(0)
        , u4BufSize(0)
        , u4Stride(0)
        , width(0)
        , height(0)
        {}
};

struct EGNInitInfo {
  MUINT16 MAX_SRC_IMG_WIDTH;
  MUINT16 MAX_SRC_IMG_HEIGHT;
  MINT16 feature_threshold;
  MUINT16 pyramid_width;
  MUINT16 pyramid_height;
  MUINT32 fd_version;
  MUINT32 attr_version;
  MBOOL IS_FDVT_SECURE;
  MUINT32 SEC_MEM_TYPE;
  MUINT32 fld_version;
  MUINT16 landmark_count;
  EGNInitInfo()
      : MAX_SRC_IMG_WIDTH(0),
        MAX_SRC_IMG_HEIGHT(0),
        feature_threshold(5),
        pyramid_width(480),
        pyramid_height(480),
        fd_version(0),
        attr_version(0),
        IS_FDVT_SECURE(0),
        SEC_MEM_TYPE(1),
        fld_version(0),
        landmark_count(0){}
};

struct FDRESULT {
  MUINT16 anchor_x0[MAX_FACE_NUM];
  MUINT16 anchor_x1[MAX_FACE_NUM];
  MUINT16 anchor_y0[MAX_FACE_NUM];
  MUINT16 anchor_y1[MAX_FACE_NUM];
  MINT16 rop_landmark_score0[MAX_FACE_NUM];
  MINT16 rop_landmark_score1[MAX_FACE_NUM];
  MINT16 rop_landmark_score2[MAX_FACE_NUM];
  MINT16 anchor_score[MAX_FACE_NUM];
  MINT16 rip_landmark_score0[MAX_FACE_NUM];
  MINT16 rip_landmark_score1[MAX_FACE_NUM];
  MINT16 rip_landmark_score2[MAX_FACE_NUM];
  MINT16 rip_landmark_score3[MAX_FACE_NUM];
  MINT16 rip_landmark_score4[MAX_FACE_NUM];
  MINT16 rip_landmark_score5[MAX_FACE_NUM];
  MINT16 rip_landmark_score6[MAX_FACE_NUM];
  MUINT16 face_result_index[MAX_FACE_NUM];
  MUINT16 anchor_index[MAX_FACE_NUM];
  MUINT32 fd_partial_result;
  FDRESULT()
      : anchor_x0{0},
        anchor_x1{0},
        anchor_y0{0},
        anchor_y1{0},
        rop_landmark_score0{0},
        rop_landmark_score1{0},
        rop_landmark_score2{0},
        anchor_score{0},
        rip_landmark_score0{0},
        rip_landmark_score1{0},
        rip_landmark_score2{0},
        rip_landmark_score3{0},
        rip_landmark_score4{0},
        rip_landmark_score5{0},
        rip_landmark_score6{0},
        face_result_index{0},
        anchor_index{0},
        fd_partial_result(0) {}
};

struct MERGED_AGERESULT {
  MINT16 RESULT[2];  // RESULT[Feature]
  MERGED_AGERESULT() : RESULT{0} {}
};

struct RACERESULT {
  MINT16 RESULT[4][64];  // RESULT[Channel][Feature]
  RACERESULT() : RESULT{0} {}
};

struct MERGED_GENDERRESULT {
  MINT16 RESULT[2];  // RESULT[Feature]
  MERGED_GENDERRESULT() : RESULT{0} {}
};

struct MERGED_IS_INDIANRESULT {
  MINT16 RESULT[2];  // RESULT[Feature]
  MERGED_IS_INDIANRESULT() : RESULT{0} {}
};

struct MERGED_RACERESULT {
  MINT16 RESULT[4];  // RESULT[Feature]
  MERGED_RACERESULT() : RESULT{0} {}
};

struct RIPRESULT {
  MINT16 RESULT[7][64];  // RESULT[Channel][Feature]
  RIPRESULT() : RESULT{0} {}
};
struct ROPRESULT {
  MINT16 RESULT[3][64];  // RESULT[Channel][Feature]
  ROPRESULT() : RESULT{0} {}
};

struct MERGED_RIPRESULT {
  MINT16 RESULT[7];  // RESULT[Feature]
  MERGED_RIPRESULT() : RESULT{0} {}
};

struct MERGED_ROPRESULT {
  MINT16 RESULT[3];  // RESULT[Feature]
  MERGED_ROPRESULT() : RESULT{0} {}
};

struct FLD_LANDMARK{
  MUINT16 x;
  MUINT16 y;
};


struct ATTRIBUTE_RESULT {
  unsigned char *RPN17_RLT; /* for bit-true check */
  unsigned char *RPN20_RLT; /* for bit-true check */
  unsigned char *RPN22_RLT; /* for bit-true check */
  unsigned char *RPN25_RLT; /* for bit-true check */

  struct RACERESULT RACE_RESULT;
  struct MERGED_AGERESULT MERGED_AGE_RESULT;
  struct MERGED_GENDERRESULT MERGED_GENDER_RESULT;
  struct MERGED_IS_INDIANRESULT MERGED_IS_INDIAN_RESULT;
  struct MERGED_RACERESULT MERGED_RACE_RESULT;
};

struct POSE_RESULT {
  struct RIPRESULT RIP_RESULT;
  struct ROPRESULT ROP_RESULT;
  struct MERGED_RIPRESULT MERGED_RIP_RESULT;
  struct MERGED_ROPRESULT MERGED_ROP_RESULT;
};

struct FLD_RESULT{
  struct FLD_LANDMARK *fld_landmark;
  MINT16 fld_out_rip;
  MINT16 fld_out_rop;
  MUINT16 confidence;
  MINT16 blinkscore;
};

struct FD_RESULT {
  MUINT16 FD_PYRAMID0_NUM;
  MUINT16 FD_PYRAMID1_NUM;
  MUINT16 FD_PYRAMID2_NUM;
  MUINT16 FD_TOTAL_NUM;
  unsigned char *RPN31_RLT; /* for bit-true check */
  unsigned char *RPN63_RLT; /* for bit-true check */
  unsigned char *RPN95_RLT; /* for bit-true check */
  struct FDRESULT PYRAMID0_RESULT;
  struct FDRESULT PYRAMID1_RESULT;
  struct FDRESULT PYRAMID2_RESULT;
  FD_RESULT()
      : FD_PYRAMID0_NUM{0},
        FD_PYRAMID1_NUM{0},
        FD_PYRAMID2_NUM{0},
        RPN31_RLT{NULL},
        RPN63_RLT{NULL},
        RPN95_RLT{NULL},
        FD_TOTAL_NUM(0) {}
};

// struct TuningRegs
// {
// };

struct DPE_feedback {
    MUINT32 reg1;
    MUINT32 reg2;
    DPE_feedback()
        : reg1(0)
        , reg2(0)
        {}
};
/*
typedef struct
{
    unsigned int                   DVS_ME_00;           //1B100300
    unsigned int                   DVS_ME_01;           //1B100304
    unsigned int                   DVS_ME_02;           //1B100308
    unsigned int                   DVS_ME_03;           //1B10030C
    unsigned int                   DVS_ME_04;           //1B100310
    unsigned int                   DVS_ME_05;           //1B100314
    unsigned int                   DVS_ME_06;           //1B100318
    unsigned int                   DVS_ME_07;           //1B10031C
    unsigned int                   DVS_ME_08;           //1B100320
    unsigned int                   DVS_ME_09;           //1B100324
    unsigned int                   DVS_ME_10;           //1B100328
    unsigned int                   DVS_ME_11;           //1B10032C
    unsigned int                   DVS_ME_12;           //1B100330
    unsigned int                   DVS_ME_13;           //1B100334
    unsigned int                   DVS_ME_14;           //1B100338
    unsigned int                   DVS_ME_15;           //1B10033C
    unsigned int                   DVS_ME_16;           //1B100340
    unsigned int                   DVS_ME_17;           //1B100344
    unsigned int                   DVS_ME_18;           //1B100348
    unsigned int                   DVS_ME_19;           //1B10034C
    unsigned int                   DVS_ME_20;           //1B100350
    unsigned int                   DVS_ME_21;           //1B100354
    unsigned int                   DVS_ME_22;           //1B100358
    unsigned int                   DVS_ME_23;           //1B10035C
    unsigned int                   DVS_ME_24;           //1B100360
}DVS_ME_CFG;*/

struct DVS_ME_CFG {
  unsigned int DVS_ME_00;
  unsigned int DVS_ME_01;
  unsigned int DVS_ME_02;
  unsigned int DVS_ME_03;
  unsigned int DVS_ME_04;
  unsigned int DVS_ME_06;
  unsigned int DVS_ME_07;
  unsigned int DVS_ME_08;
  unsigned int DVS_ME_09;
  unsigned int DVS_ME_10;
  unsigned int DVS_ME_11;
  unsigned int DVS_ME_12;
  unsigned int DVS_ME_13;
  unsigned int DVS_ME_14;
  unsigned int DVS_ME_15;
  unsigned int DVS_ME_16;
  unsigned int DVS_ME_17;
  unsigned int DVS_ME_18;
  unsigned int DVS_ME_19;
  unsigned int DVS_ME_20;
  unsigned int DVS_ME_21;
  unsigned int DVS_ME_22;
  unsigned int DVS_ME_23;
  unsigned int DVS_ME_24;
  unsigned int DVS_ME_25;
  unsigned int DVS_ME_26;
  unsigned int DVS_ME_27;
  unsigned int DVS_ME_28;
  unsigned int DVS_ME_29;
  unsigned int DVS_ME_30;
  unsigned int DVS_ME_31;
  unsigned int DVS_ME_32;
  unsigned int DVS_ME_33;
  unsigned int DVS_ME_34;
  unsigned int DVS_ME_35;
  unsigned int DVS_ME_36;
  unsigned int DVS_ME_37;
  unsigned int DVS_ME_38;
  unsigned int DVS_ME_39;
  unsigned int DVS_DEBUG;
  unsigned int DVS_ME_RESERVED;
  unsigned int DVS_ME_ATPG;
  unsigned int DVS_ME_40;
  unsigned int DVS_ME_41;
};

struct DVS_OCC_CFG {
  unsigned int DVS_OCC_PQ_0;
  unsigned int DVS_OCC_PQ_1;
  unsigned int DVS_OCC_PQ_2;
  unsigned int DVS_OCC_PQ_3;
  unsigned int DVS_OCC_PQ_4;
  unsigned int DVS_OCC_PQ_5;
  unsigned int DVS_OCC_PQ_6;
  unsigned int DVS_OCC_PQ_7;
  unsigned int DVS_OCC_PQ_8;
  unsigned int DVS_OCC_PQ_9;
  unsigned int DVS_OCC_PQ_10;
  unsigned int DVS_OCC_PQ_11;
  unsigned int DVS_OCC_ATPG;
};
struct DVP_CORE_CFG {
  unsigned int DVP_CORE_00;
  unsigned int DVP_CORE_01;
  unsigned int DVP_CORE_02;
  unsigned int DVP_CORE_03;
  unsigned int DVP_CORE_04;
  unsigned int DVP_CORE_05;
  unsigned int DVP_CORE_06;
  unsigned int DVP_CORE_07;
  unsigned int DVP_CORE_08;
  unsigned int DVP_CORE_09;
  unsigned int DVP_CORE_10;
  unsigned int DVP_CORE_11;
  unsigned int DVP_CORE_12;
  unsigned int DVP_CORE_13;
  unsigned int DVP_CORE_14;
  unsigned int DVP_CORE_15;
  unsigned int DVP_CORE_16;
};

// ----------------- DPE_DVS_OCC  Grouping Definitions -------------------
/*typedef struct
{
    unsigned int                DVS_OCC_PQ_0;        //1B1003A0
    unsigned int                DVS_OCC_PQ_1;        //1B1003A4
    unsigned int                DVS_OCC_PQ_2;        //1B1003A8
    unsigned int                DVS_OCC_PQ_3;        //1B1003AC
    unsigned int                DVS_OCC_PQ_4;        //1B1003B0
    unsigned int                DVS_OCC_PQ_5;        //1B1003B4
}DVS_OCC_CFG;

// ----------------- DPE_DVP_CTRL  Grouping Definitions -------------------
typedef struct
{
    unsigned int                 DVP_CORE_00;         //1B100900
    unsigned int                 DVP_CORE_01;         //1B100904
    unsigned int                 DVP_CORE_02;         //1B100908
    unsigned int                 DVP_CORE_03;         //1B10090C
    unsigned int                 DVP_CORE_04;         //1B100910
    unsigned int                 DVP_CORE_05;         //1B100914
    unsigned int                 DVP_CORE_06;         //1B100918
    unsigned int                 DVP_CORE_07;         //1B10091C
    unsigned int                 DVP_CORE_08;         //1B100920
    unsigned int                 DVP_CORE_09;         //1B100924
    unsigned int                 DVP_CORE_10;         //1B100928
    unsigned int                 DVP_CORE_11;         //1B10092C
    unsigned int                 DVP_CORE_12;         //1B100930
    unsigned int                 DVP_CORE_13;         //1B100934
    unsigned int                 DVP_CORE_14;         //1B100938
    unsigned int                 DVP_CORE_15;         //1B10093C
}DVP_CORE_CFG;
*/

enum DPE_IRQ_CLEAR_ENUM {
  DPE_IRQ_CLEAR_NONE,
  DPE_IRQ_CLEAR_WAIT,
  DPE_IRQ_WAIT_CLEAR,
  DPE_IRQ_CLEAR_STATUS,
  DPE_IRQ_CLEAR_ALL
};
enum DPE_IRQ_TYPE_ENUM {
  DPE_IRQ_TYPE_INT_DVP_ST,
  DPE_IRQ_TYPE_INT_DVS_ST,
  DPE_IRQ_TYPE_AMOUNT
};
struct DPE_WAIT_IRQ_STRUCT_Com {
  enum DPE_IRQ_CLEAR_ENUM Clear;
  enum DPE_IRQ_TYPE_ENUM Type;
  unsigned int Status;
  unsigned int Timeout;
  int UserKey;
  int ProcessID;
  unsigned int bDumpReg;
};
struct DPE_CLEAR_IRQ_STRUCT {
  enum DPE_IRQ_TYPE_ENUM Type;
  int UserKey;
  unsigned int Status;
};
struct DPE_Kernel_Config_Com {
  unsigned int DVS_CTRL00;
  unsigned int DVS_CTRL01;
  unsigned int DVS_CTRL02;
  unsigned int DVS_CTRL03;
  unsigned int DVS_CTRL06;
  unsigned int DVS_CTRL07;
  unsigned int DVS_IRQ_00;
  unsigned int DVS_CTRL_STATUS0;
  unsigned int DVS_CTRL_STATUS2;
  unsigned int DVS_IRQ_STATUS;
  unsigned int DVS_FRM_STATUS0;
  unsigned int DVS_FRM_STATUS1;
  unsigned int DVS_CUR_STATUS;
  unsigned int DVS_SRC_CTRL;
  unsigned int DVS_CRC_CTRL;
  unsigned int DVS_CRC_IN;
  unsigned int DVS_DRAM_STA0;
  unsigned int DVS_DRAM_STA1;
  unsigned int DVS_DRAM_ULT;
  unsigned int DVS_DRAM_PITCH;
  unsigned int DVS_SRC_00;
  unsigned int DVS_SRC_01;
  unsigned int DVS_SRC_02;
  unsigned int DVS_SRC_03;
  unsigned int DVS_SRC_04;
  unsigned int DVS_SRC_05_L_FRM0;
  unsigned int DVS_SRC_06_L_FRM1;
  unsigned int DVS_SRC_07_L_FRM2;
  unsigned int DVS_SRC_08_L_FRM3;
  unsigned int DVS_SRC_09_R_FRM0;
  unsigned int DVS_SRC_10_R_FRM1;
  unsigned int DVS_SRC_11_R_FRM2;
  unsigned int DVS_SRC_12_R_FRM3;
  unsigned int DVS_SRC_13_L_VMAP0;
  unsigned int DVS_SRC_14_L_VMAP1;
  unsigned int DVS_SRC_15_L_VMAP2;
  unsigned int DVS_SRC_16_L_VMAP3;
  unsigned int DVS_SRC_17_R_VMAP0;
  unsigned int DVS_SRC_18_R_VMAP1;
  unsigned int DVS_SRC_19_R_VMAP2;
  unsigned int DVS_SRC_20_R_VMAP3;
  unsigned int DVS_SRC_21_P4_L_DV_ADR;
  unsigned int DVS_SRC_26_OCCDV0;
  unsigned int DVS_SRC_27_OCCDV1;
  unsigned int DVS_SRC_28_OCCDV2;
  unsigned int DVS_SRC_29_OCCDV3;
  unsigned int DVS_SRC_34_P4_R_DV_ADR;
  unsigned int DVS_SRC_42_OCCDV_EXT0;
  unsigned int DVS_SRC_43_OCCDV_EXT1;
  unsigned int DVS_SRC_44_OCCDV_EXT2;
  unsigned int DVS_SRC_45_OCCDV_EXT3;
  unsigned int DVS_SRC_46;
  unsigned int DVS_CRC_OUT_0;
  unsigned int DVS_CRC_OUT_1;
  unsigned int DVS_CRC_OUT_2;
  unsigned int DVS_CRC_OUT_3;
  unsigned int DVS_DRAM_SEC;
  unsigned int DVS_PD_SRC_00_L_FRM0;
  unsigned int DVS_PD_SRC_01_L_FRM1;
  unsigned int DVS_PD_SRC_02_L_FRM2;
  unsigned int DVS_PD_SRC_03_L_FRM3;
  unsigned int DVS_PD_SRC_04_R_FRM0;
  unsigned int DVS_PD_SRC_05_R_FRM1;
  unsigned int DVS_PD_SRC_06_R_FRM2;
  unsigned int DVS_PD_SRC_07_R_FRM3;
  unsigned int DVS_PD_SRC_08_OCCDV0;
  unsigned int DVS_PD_SRC_09_OCCDV1;
  unsigned int DVS_PD_SRC_10_OCCDV2;
  unsigned int DVS_PD_SRC_11_OCCDV3;
  unsigned int DVS_PD_SRC_12_OCCDV_EXT0;
  unsigned int DVS_PD_SRC_13_OCCDV_EXT1;
  unsigned int DVS_PD_SRC_14_OCCDV_EXT2;
  unsigned int DVS_PD_SRC_15_OCCDV_EXT3;
  unsigned int DVS_PD_SRC_16_DCV_CONF0;
  unsigned int DVS_PD_SRC_17_DCV_CONF1;
  unsigned int DVS_PD_SRC_18_DCV_CONF2;
  unsigned int DVS_PD_SRC_19_DCV_CONF3;
  unsigned int DVS_CTRL_RESERVED;
  unsigned int DVS_CTRL_ATPG;
  unsigned int DVS_ME_00;
  unsigned int DVS_ME_01;
  unsigned int DVS_ME_02;
  unsigned int DVS_ME_03;
  unsigned int DVS_ME_04;
  unsigned int DVS_ME_05;
  unsigned int DVS_ME_06;
  unsigned int DVS_ME_07;
  unsigned int DVS_ME_08;
  unsigned int DVS_ME_09;
  unsigned int DVS_ME_10;
  unsigned int DVS_ME_11;
  unsigned int DVS_ME_12;
  unsigned int DVS_ME_13;
  unsigned int DVS_ME_14;
  unsigned int DVS_ME_15;
  unsigned int DVS_ME_16;
  unsigned int DVS_ME_17;
  unsigned int DVS_ME_18;
  unsigned int DVS_ME_19;
  unsigned int DVS_ME_20;
  unsigned int DVS_ME_21;
  unsigned int DVS_ME_22;
  unsigned int DVS_ME_23;
  unsigned int DVS_ME_24;
  unsigned int DVS_ME_25;
  unsigned int DVS_ME_26;
  unsigned int DVS_ME_27;
  unsigned int DVS_ME_28;
  unsigned int DVS_ME_29;
  unsigned int DVS_ME_30;
  unsigned int DVS_ME_31;
  unsigned int DVS_ME_32;
  unsigned int DVS_ME_33;
  unsigned int DVS_ME_34;
  unsigned int DVS_ME_35;
  unsigned int DVS_ME_36;
  unsigned int DVS_ME_37;
  unsigned int DVS_ME_38;
  unsigned int DVS_ME_39;
  unsigned int DVS_DEBUG;
  unsigned int DVS_ME_RESERVED;
  unsigned int DVS_ME_ATPG;
  unsigned int DVS_ME_40;
  unsigned int DVS_ME_41;
  unsigned int DVS_OCC_PQ_0;
  unsigned int DVS_OCC_PQ_1;
  unsigned int DVS_OCC_PQ_2;
  unsigned int DVS_OCC_PQ_3;
  unsigned int DVS_OCC_PQ_4;
  unsigned int DVS_OCC_PQ_5;
  unsigned int DVS_OCC_PQ_6;
  unsigned int DVS_OCC_PQ_7;
  unsigned int DVS_OCC_PQ_8;
  unsigned int DVS_OCC_PQ_9;
  unsigned int DVS_OCC_PQ_10;
  unsigned int DVS_OCC_PQ_11;
  unsigned int DVS_OCC_ATPG;
  unsigned int DVP_CTRL00;
  unsigned int DVP_CTRL01;
  unsigned int DVP_CTRL02;
  unsigned int DVP_CTRL03;
  unsigned int DVP_CTRL04;
  unsigned int DVP_CTRL07;
  unsigned int DVP_IRQ_00;
  unsigned int DVP_IRQ_01;
  unsigned int DVP_CTRL_STATUS0;
  unsigned int DVP_CTRL_STATUS1;
  unsigned int DVP_CTRL_STATUS2;
  unsigned int DVP_IRQ_STATUS;
  unsigned int DVP_FRM_STATUS0;
  unsigned int DVP_FRM_STATUS2;
  unsigned int DVP_CUR_STATUS;
  unsigned int DVP_SRC_00;
  unsigned int DVP_SRC_01;
  unsigned int DVP_SRC_02;
  unsigned int DVP_SRC_03;
  unsigned int DVP_SRC_04;
  unsigned int DVP_SRC_05_Y_FRM0;
  unsigned int DVP_SRC_06_Y_FRM1;
  unsigned int DVP_SRC_07_Y_FRM2;
  unsigned int DVP_SRC_08_Y_FRM3;
  unsigned int DVP_SRC_09_C_FRM0;
  unsigned int DVP_SRC_10_C_FRM1;
  unsigned int DVP_SRC_11_C_FRM2;
  unsigned int DVP_SRC_12_C_FRM3;
  unsigned int DVP_SRC_13_OCCDV0;
  unsigned int DVP_SRC_14_OCCDV1;
  unsigned int DVP_SRC_15_OCCDV2;
  unsigned int DVP_SRC_16_OCCDV3;
  unsigned int DVP_SRC_17_CRM;
  unsigned int DVP_SRC_18_ASF_RMDV;
  unsigned int DVP_SRC_19_ASF_RDDV;
  unsigned int DVP_SRC_20_ASF_DV0;
  unsigned int DVP_SRC_21_ASF_DV1;
  unsigned int DVP_SRC_22_ASF_DV2;
  unsigned int DVP_SRC_23_ASF_DV3;
  unsigned int DVP_SRC_24_WMF_HFDV;
  unsigned int DVP_SRC_25_WMF_DV0;
  unsigned int DVP_SRC_26_WMF_DV1;
  unsigned int DVP_SRC_27_WMF_DV2;
  unsigned int DVP_SRC_28_WMF_DV3;
  unsigned int DVP_CORE_00;
  unsigned int DVP_CORE_01;
  unsigned int DVP_CORE_02;
  unsigned int DVP_CORE_03;
  unsigned int DVP_CORE_04;
  unsigned int DVP_CORE_05;
  unsigned int DVP_CORE_06;
  unsigned int DVP_CORE_07;
  unsigned int DVP_CORE_08;
  unsigned int DVP_CORE_09;
  unsigned int DVP_CORE_10;
  unsigned int DVP_CORE_11;
  unsigned int DVP_CORE_12;
  unsigned int DVP_CORE_13;
  unsigned int DVP_CORE_14;
  unsigned int DVP_CORE_15;
  unsigned int DVP_CORE_16;
  unsigned int DVP_SRC_CTRL;
  unsigned int DVP_CTRL_RESERVED;
  unsigned int DVP_CTRL_ATPG;
  unsigned int DVP_CRC_OUT_0;
  unsigned int DVP_CRC_OUT_1;
  unsigned int DVP_CRC_OUT_2;
  unsigned int DVP_CRC_CTRL;
  unsigned int DVP_CRC_OUT;
  unsigned int DVP_CRC_IN;
  unsigned int DVP_DRAM_STA;
  unsigned int DVP_DRAM_ULT;
  unsigned int DVP_DRAM_PITCH;
  unsigned int DVP_CORE_CRC_IN;
  unsigned int DVP_EXT_SRC_13_OCCDV0;
  unsigned int DVP_EXT_SRC_14_OCCDV1;
  unsigned int DVP_EXT_SRC_15_OCCDV2;
  unsigned int DVP_EXT_SRC_16_OCCDV3;
  unsigned int DVP_EXT_SRC_18_ASF_RMDV;
  unsigned int DVP_EXT_SRC_19_ASF_RDDV;
  unsigned int DVP_EXT_SRC_20_ASF_DV0;
  unsigned int DVP_EXT_SRC_21_ASF_DV1;
  unsigned int DVP_EXT_SRC_22_ASF_DV2;
  unsigned int DVP_EXT_SRC_23_ASF_DV3;
  unsigned int DPE_MODE;
};



struct DVS_SubModule_EN {
    bool sbf_en;
    bool conf_en;
    bool occ_en;
    DVS_SubModule_EN()
      : sbf_en(0)
      , conf_en(1)
      , occ_en(1)
      {}
};

struct DVP_SubModule_EN {
    bool asf_crm_en;
    bool asf_rm_en;
    bool asf_rd_en;
    bool asf_hf_en;
    bool wmf_hf_en;
    bool wmf_filt_en;
    unsigned int asf_hf_rounds;
    unsigned int asf_nb_rounds;
    unsigned int wmf_filt_rounds;
    bool asf_recursive_en;
    DVP_SubModule_EN()
     : asf_crm_en(1)
     , asf_rm_en(1)
     , asf_rd_en(1)
     , asf_hf_en(1)
     , wmf_hf_en(0)
     , wmf_filt_en(0)
     , asf_hf_rounds(2)
     , asf_nb_rounds(2)
     , wmf_filt_rounds(1)
     , asf_recursive_en(1)
     {}
};

struct DVS_Iteration {
    unsigned int y_IterTimes;
    unsigned int y_IterStartDirect_0;
    unsigned int y_IterStartDirect_1;
    unsigned int x_IterStartDirect_0;
    unsigned int x_IterStartDirect_1;
    DVS_Iteration()
      : y_IterTimes(1)
      , y_IterStartDirect_0(0)
      , y_IterStartDirect_1(1)
      , x_IterStartDirect_0(0)
      , x_IterStartDirect_1(1)
      {}
};


struct DVS_Settings {
  enum DPE_MAINEYE_SELET main_EyeSel;
  struct DVS_ME_CFG TuningBuf_ME;
  struct DVS_OCC_CFG TuningBuf_OCC;
  struct DVS_SubModule_EN SubModule_EN;
  struct DVS_Iteration Iteration;
  bool is_pd_mode;
  unsigned int pd_frame_num;  // set by driver
  unsigned int pd_st_x;  // set by driver
  unsigned int frm_width;
  unsigned int frm_height;
  unsigned int l_eng_start_x;
  unsigned int r_eng_start_x;
  unsigned int eng_start_y;
  unsigned int eng_width;
  unsigned int eng_height;
  unsigned int occ_width;
  unsigned int dram_out_pitch_en;
  unsigned int dram_out_pitch;
  unsigned int occ_start_x;
  unsigned int dram_pxl_pitch;
  unsigned int input_offset;
  unsigned int output_offset;
  unsigned int out_adj_en;
  unsigned int out_adj_dv_en;
  unsigned int out_adj_dv_width;
  unsigned int out_adj_dv_high;
    DVS_Settings()
      : main_EyeSel(DPE_RIGHT)
      , is_pd_mode(0)
      , pd_frame_num(0)
      , frm_width(0)
      , frm_height(0)
      , l_eng_start_x(0)
      , r_eng_start_x(0)
      , eng_start_y(0)
      , eng_width(0)
      , eng_height(0)
      , occ_width(0) {
          memset(&TuningBuf_ME, 0x0, sizeof(TuningBuf_ME));
          memset(&TuningBuf_OCC, 0x0, sizeof(TuningBuf_OCC));
      }
};

struct DVP_Settings {
  enum DPE_MAINEYE_SELET main_EyeSel;
  bool Y_only;
  struct DVP_CORE_CFG TuningBuf_CORE;
  struct DVP_SubModule_EN SubModule_EN;
  unsigned int frm_width;
  unsigned int frm_height;
  unsigned int eng_start_x;  // engStart_x
  unsigned int eng_start_y;
  unsigned int eng_width;
  unsigned int eng_height;
    DVP_Settings()
      : main_EyeSel(DPE_RIGHT)
      , Y_only(0)
      , frm_width(0)
      , frm_height(0)
      , eng_start_x(0)
      , eng_start_y(0)
      , eng_width(0)
      , eng_height(0) {
        memset(&TuningBuf_CORE, 0x0, sizeof(TuningBuf_CORE));
      }
};
struct DPE_Config_map {
  unsigned int Dpe_InBuf_SrcImg_Y_L_fd;
  unsigned int Dpe_InBuf_SrcImg_Y_L_Pre_fd;
  unsigned int Dpe_InBuf_SrcImg_Y_L_Ofs;
  unsigned int Dpe_InBuf_SrcImg_Y_L_Pre_Ofs;
  unsigned int Dpe_InBuf_SrcImg_Y_R_fd;
  unsigned int Dpe_InBuf_SrcImg_Y_R_Pre_fd;
  unsigned int Dpe_InBuf_SrcImg_Y_R_Ofs;
  unsigned int Dpe_InBuf_SrcImg_Y_R_Pre_Ofs;
  unsigned int Dpe_InBuf_SrcImg_Y_fd;
  unsigned int Dpe_InBuf_SrcImg_Y_Ofs;
  unsigned int Dpe_InBuf_SrcImg_C_fd;
  unsigned int Dpe_InBuf_SrcImg_C_Ofs;
  unsigned int Dpe_InBuf_ValidMap_L_fd;
  unsigned int Dpe_InBuf_ValidMap_L_Ofs;
  unsigned int Dpe_InBuf_ValidMap_R_fd;
  unsigned int Dpe_InBuf_ValidMap_R_Ofs;
  unsigned int Dpe_OutBuf_CONF_fd;
  unsigned int Dpe_OutBuf_CONF_Ofs;
  unsigned int Dpe_OutBuf_OCC_fd;
  unsigned int Dpe_OutBuf_OCC_Ofs;
  unsigned int Dpe_OutBuf_OCC_Ext_fd;
  unsigned int Dpe_OutBuf_OCC_Ext_Ofs;
  unsigned int Dpe_InBuf_OCC_fd;
  unsigned int Dpe_InBuf_OCC_Ofs;
  unsigned int Dpe_InBuf_OCC_Ext_fd;
  unsigned int Dpe_InBuf_OCC_Ext_Ofs;
  unsigned int Dpe_OutBuf_CRM_fd;
  unsigned int Dpe_OutBuf_CRM_Ofs;
  unsigned int Dpe_OutBuf_ASF_RD_fd;
  unsigned int Dpe_OutBuf_ASF_RD_Ofs;
  unsigned int Dpe_OutBuf_ASF_RD_Ext_fd;
  unsigned int Dpe_OutBuf_ASF_RD_Ext_Ofs;
  unsigned int Dpe_OutBuf_ASF_HF_fd;
  unsigned int Dpe_OutBuf_ASF_HF_Ofs;
  unsigned int Dpe_OutBuf_ASF_HF_Ext_fd;
  unsigned int Dpe_OutBuf_ASF_HF_Ext_Ofs;
  unsigned int Dpe_OutBuf_WMF_FILT_fd;
  unsigned int Dpe_OutBuf_WMF_FILT_Ofs;
  unsigned int DVS_SRC_21_INTER_MEDV_fd;
  unsigned int DVS_SRC_21_INTER_MEDV_Ofs;
  unsigned int DVS_SRC_34_DCV_L_FRM0_fd;
  unsigned int DVS_SRC_34_DCV_L_FRM0_Ofs;
  unsigned int DVP_SRC_18_ASF_RMDV_fd;
  unsigned int DVP_SRC_18_ASF_RMDV_Ofs;
  unsigned int DVP_SRC_24_WMF_HFDV_fd;
  unsigned int DVP_SRC_24_WMF_HFDV_Ofs;
  unsigned int DVP_EXT_SRC_18_ASF_RMDV_fd;
  unsigned int DVP_EXT_SRC_18_ASF_RMDV_Ofs;
  unsigned int Dpe_InBuf_P4_L_DV_fd;
  unsigned int Dpe_InBuf_P4_L_DV_Ofs;
  unsigned int Dpe_InBuf_P4_R_DV_fd;
  unsigned int Dpe_InBuf_P4_R_DV_Ofs;
};

/* Constrains
 * 1. Max input frame size = 5120 * 3840
 * 2. Frame width should be 16x, frame height should be 2x, which are 8bit src Y img width/height
 * 3. Allocate buffer size: OCC/ASF/WMF OutBuf size = (ALIGN128(Engine Width)) * (Engine Height)
 * 4. WMF doesn't support 16bit mode
 * 5. Always assign the same buffer into OutBuf_OCC and InBuf_OCC
 * 6. Always assign the same buffer into OutBuf_OCC_Ext and InBuf_OCC_Ext in 16Bit mode
*/

struct DPEConfig {
  enum DPE_MODE DpeengineSelect;
  unsigned int Dpe_is16BitMode;
  struct DVS_Settings Dpe_DVSSettings;
  struct DVP_Settings Dpe_DVPSettings;
  struct DPE_Config_map DPE_DMapSettings;
  unsigned int Dpe_InBuf_SrcImg_Y_L;
  unsigned int Dpe_InBuf_SrcImg_Y_R;
  unsigned int Dpe_InBuf_SrcImg_Y;
  unsigned int Dpe_InBuf_SrcImg_C;
  unsigned int Dpe_InBuf_ValidMap_L;
  unsigned int Dpe_InBuf_ValidMap_R;
  unsigned int Dpe_OutBuf_CONF;
  unsigned int Dpe_OutBuf_OCC;
  unsigned int Dpe_OutBuf_OCC_Ext;
  unsigned int Dpe_InBuf_OCC;
  unsigned int Dpe_InBuf_OCC_Ext;
  unsigned int Dpe_OutBuf_CRM;
  unsigned int Dpe_OutBuf_ASF_RM;
  unsigned int Dpe_OutBuf_ASF_RM_Ext;
  unsigned int Dpe_OutBuf_ASF_RD;
  unsigned int Dpe_OutBuf_ASF_RD_Ext;
  unsigned int Dpe_OutBuf_ASF_HF;
  unsigned int Dpe_OutBuf_ASF_HF_Ext;
  unsigned int Dpe_OutBuf_WMF_HF;
  unsigned int Dpe_OutBuf_WMF_FILT;
  unsigned int DVP_SRC_18_ASF_RMDV;
  unsigned int DVP_SRC_24_WMF_HFDV;
  unsigned int DVP_EXT_SRC_18_ASF_RMDV;
  unsigned int Dpe_InBuf_SrcImg_Y_L_Pre;
  unsigned int Dpe_InBuf_SrcImg_Y_R_Pre;
  unsigned int Dpe_InBuf_P4_L_DV;
  unsigned int Dpe_InBuf_P4_R_DV;
  unsigned char *DVS_pxInDram_l;
  unsigned char *DVS_pxInDram_r;
  unsigned char *DVS_vmapInDram_l;
  unsigned char *DVS_vmapInDram_r;
  unsigned char *DVS_occInDram;
  unsigned char *DVS_occextInDram;
  unsigned char *DVP_pxInDram_Y;
  unsigned char *DVP_pxInDram_C;
  unsigned char *DVP_pxInDram_occ;
  unsigned char *DVP_crmInDram;
  unsigned char *DVP_asf_rd_outDram;
  unsigned char *DVP_asf_hf_outDram;
  unsigned char *DVP_wmf_filt_outDram;
  struct DPE_feedback Dpe_feedback;
  DPEConfig()  // HW Default value
    : DpeengineSelect(MODE_DVS_DVP_BOTH)
    , Dpe_is16BitMode(0)
    , Dpe_InBuf_SrcImg_Y_L(0x0)
    , Dpe_InBuf_SrcImg_Y_R(0x0)
    , Dpe_InBuf_SrcImg_Y(0x0)
    , Dpe_InBuf_SrcImg_C(0x0)
    , Dpe_InBuf_ValidMap_L(0x0)
    , Dpe_InBuf_ValidMap_R(0x0)
    , Dpe_OutBuf_CONF(0x0)
    , Dpe_OutBuf_OCC(0x0)
    , Dpe_OutBuf_OCC_Ext(0x0)
    , Dpe_InBuf_OCC(0x0)
    , Dpe_InBuf_OCC_Ext(0x0)
    , Dpe_OutBuf_CRM(0x0)
    //, Dpe_OutBuf_ASF_RM(0x0)
    //, Dpe_OutBuf_ASF_RM_Ext(0x0)
    , Dpe_OutBuf_ASF_RD(0x0)
    , Dpe_OutBuf_ASF_RD_Ext(0x0)
    , Dpe_OutBuf_ASF_HF(0x0)
    , Dpe_OutBuf_ASF_HF_Ext(0x0)
    //, Dpe_OutBuf_WMF_HF(0x0)
    , Dpe_OutBuf_WMF_FILT(0x0)
    {}
};

struct DPE_Request_com {
  unsigned int m_ReqNum;
  struct DPEConfig * mpDpeConfig;
};

/*
struct DPE_Config
{
    DPEMODE		Dpe_engineSelect;
    unsigned int	Dpe_is16BitMode;
    struct DVS_Settings	Dpe_DVSSettings;
    struct DVP_Settings	Dpe_DVPSettings;
    MUINT32 	Dpe_InBuf_SrcImg_Y_L;
    MUINT32 	Dpe_InBuf_SrcImg_Y_R;
    MUINT32 	Dpe_InBuf_SrcImg_Y;
    MUINT32 	Dpe_InBuf_SrcImg_C;
    MUINT32 	Dpe_InBuf_ValidMap_L;
    MUINT32 	Dpe_InBuf_ValidMap_R;
    MUINT32 	Dpe_OutBuf_CONF;
    MUINT32 	Dpe_OutBuf_OCC;
    MUINT32 	Dpe_OutBuf_OCC_Ext;

    MUINT32 	Dpe_InBuf_OCC;
    MUINT32 	Dpe_InBuf_OCC_Ext;
    MUINT32 	Dpe_OutBuf_CRM;
    //MUINT32 	Dpe_OutBuf_ASF_RM;
    //MUINT32 	Dpe_OutBuf_ASF_RM_Ext;
    MUINT32 	Dpe_OutBuf_ASF_RD;
    MUINT32 	Dpe_OutBuf_ASF_RD_Ext;
    MUINT32 	Dpe_OutBuf_ASF_HF;
    MUINT32 	Dpe_OutBuf_ASF_HF_Ext;
    //MUINT32 	Dpe_OutBuf_WMF_HF;
    MUINT32 	Dpe_OutBuf_WMF_FILT;
    DPE_feedback	Dpe_feedback;
        DPE_Config()     //HW Default value
            : Dpe_engineSelect(MODE_DVS_DVP_BOTH)
            , Dpe_is16BitMode(0)
            , Dpe_InBuf_SrcImg_Y_L(0x0)
            , Dpe_InBuf_SrcImg_Y_R(0x0)
            , Dpe_InBuf_SrcImg_Y(0x0)
            , Dpe_InBuf_SrcImg_C(0x0)
            , Dpe_InBuf_ValidMap_L(0x0)
            , Dpe_InBuf_ValidMap_R(0x0)
            , Dpe_OutBuf_CONF(0x0)
            , Dpe_OutBuf_OCC(0x0)
            , Dpe_OutBuf_OCC_Ext(0x0)
            , Dpe_InBuf_OCC(0x0)
            , Dpe_InBuf_OCC_Ext(0x0)
            , Dpe_OutBuf_CRM(0x0)
            //, Dpe_OutBuf_ASF_RM(0x0)
            //, Dpe_OutBuf_ASF_RM_Ext(0x0)
            , Dpe_OutBuf_ASF_RD(0x0)
            , Dpe_OutBuf_ASF_RD_Ext(0x0)
            , Dpe_OutBuf_ASF_HF(0x0)
            , Dpe_OutBuf_ASF_HF_Ext(0x0)
            //, Dpe_OutBuf_WMF_HF(0x0)
            , Dpe_OutBuf_WMF_FILT(0x0)
            {}
};
*/
/******************************************************************************
 *
 ******************************************************************************/
};  // namespace NSIoPipe
};  // namespace NSCam
#endif  // HW_DPE_ISP7SP_DPECOMMON_V30_H_

