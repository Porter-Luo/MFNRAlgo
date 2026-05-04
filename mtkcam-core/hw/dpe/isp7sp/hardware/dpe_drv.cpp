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
 * MediaTek Inc. (C) 2020. All rights reserved.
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
#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "DpeDrv"

#include <utils/Errors.h>
#include <utils/Mutex.h>    // For android::Mutex.
#include <cutils/log.h>
#include <cutils/properties.h>  // For property_get().
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <sys/types.h>
#include <sys/mman.h>
#include <linux/mman-proprietary.h>
#include <cutils/atomic.h>
#include <memory>



#include "imgsys/mtk_img_metabuf.h"

#include "../../../../hw/dpe/isp7sp/hardware/dpe_drv.h"


#define LOG_INF(fmt, arg...)        ALOGI(fmt, ##arg);
using std::make_shared;


// CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH_DPE);

// TODO(MTK) : device name - need to discuss with drv team
#define EGN_INT_WAIT_TIMEOUT_MS (1000)  // Early Poting is slow.

#define DPE_DEV_NAME "dpe"
#define DEV_VIDEO_MAX_COUNT 256
#define MAX_PATH_SIZE 255
#define DPE_BASE_HW 0x1a1a0000

#define Mate_buf_en 1

#define MASK_127 0x7F
#define CAL_ALIGN128(x) (((x)+MASK_127)&(~(MASK_127)))
#define MASK_63 0x3F
#define CAL_ALIGN64(x) (((x)+MASK_63)&(~(MASK_63)))
#define MASK_15 0xF
#define CAL_ALIGN16(x) (((x)+MASK_15)&(~(MASK_15)))


#define MY_LOGV_IF(cond, ...) do { if (cond) { MY_LOGV(__VA_ARGS__); } }while(0)
#define MY_LOGD_IF(cond, ...) do { if (cond) { MY_LOGD(__VA_ARGS__); } }while(0)
#define MY_LOGI_IF(cond, ...) do { if (cond) { MY_LOGI(__VA_ARGS__); } }while(0)
#define MY_LOGW_IF(cond, ...) do { if (cond) { MY_LOGW(__VA_ARGS__); } }while(0)
#define MY_LOGE_IF(cond, ...) do { if (cond) { MY_LOGE(__VA_ARGS__); } }while(0)
#define MY_LOGF_IF(cond, ...) do { if (cond) { MY_LOGF(__VA_ARGS__); } }while(0)

/*******************************************************************************
 * Namespace start.
 ********************************************************************************/
namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

unsigned int g_DPEumpEnable;
// unsigned int RegisterDump[200];
unsigned int gDPENDDdump_En;
unsigned int gDPENDDDVS_cnt;
unsigned int gDPENDDDVP_cnt;
unsigned int gDPENDDDVGF_cnt;
char DPE_File_Path[512];
// char DPE_DVS_File_Path[512];
// char DPE_DVP_File_Path[512];
// unsigned int DVGF_Frame_cnt;

typedef struct {
  void *virtAddr;
  int fd;
  unsigned int size;
  MINT32      memID;
  MUINTPTR    phyAddr;
}AOSP_BUF_INFO;

AOSP_BUF_INFO Imem_Buffer_Src_L;
AOSP_BUF_INFO Imem_Buffer_Src_R;
AOSP_BUF_INFO Imem_Buffer_VMap_L;
AOSP_BUF_INFO Imem_Buffer_VMap_R;
AOSP_BUF_INFO Imem_Buffer_Out_CONF;
AOSP_BUF_INFO Imem_Buffer_In_OCC;
AOSP_BUF_INFO Imem_Buffer_In_OCC_EXT;
AOSP_BUF_INFO Imem_Buffer_Out_OCC_HIST;
AOSP_BUF_INFO Imem_Buffer_Out_OCC;
AOSP_BUF_INFO Imem_Buffer_Out_OCC_EXT;
AOSP_BUF_INFO Imem_Buffer_Dvp_Y;
AOSP_BUF_INFO Imem_Buffer_Dvp_C;
AOSP_BUF_INFO Imem_Buffer_Dvp_C_Pre;
AOSP_BUF_INFO Imem_Buffer_Dvp_Y_Pre;
AOSP_BUF_INFO Imem_Buffer_Out_CRM;
AOSP_BUF_INFO Imem_Buffer_Out_WMF_RD;
AOSP_BUF_INFO Imem_Buffer_Out_ASF_RM;
AOSP_BUF_INFO Imem_Buffer_Out_ASF_RM_EXT;
AOSP_BUF_INFO Imem_Buffer_Out_ASF_RD;
AOSP_BUF_INFO Imem_Buffer_Out_ASF_RD_EXT;
AOSP_BUF_INFO Imem_Buffer_Out_ASF_HF;
AOSP_BUF_INFO Imem_Buffer_Out_ASF_HF_EXT;
AOSP_BUF_INFO Imem_Buffer_Out_WMF_FILT;
AOSP_BUF_INFO Imem_Buffer_P4_Src_L_Pre;
AOSP_BUF_INFO Imem_Buffer_P4_Src_R_Pre;
AOSP_BUF_INFO Imem_Buffer_P4_L_DV;
AOSP_BUF_INFO Imem_Buffer_P4_R_DV;
AOSP_BUF_INFO Imem_Buffer_Out_WT_Fnl;
AOSP_BUF_INFO Imem_Buffer_Out_RW_IIR;
AOSP_BUF_INFO Imem_Buffer_SWGF_Config;

/* DPE unmapped base address macro for GCE to access */
#define DVS_CTRL00_HW                (DPE_BASE_HW)
#define DVS_CTRL01_HW                (DPE_BASE_HW + 0x004)
#define DVS_CTRL02_HW                (DPE_BASE_HW + 0x008)
#define DVS_CTRL03_HW                (DPE_BASE_HW + 0x00C)
#define DVS_CTRL06_HW                (DPE_BASE_HW + 0x018)
#define DVS_CTRL07_HW                (DPE_BASE_HW + 0x01C)
#define DVS_IRQ_00_HW                (DPE_BASE_HW + 0x040)
#define DVS_CTRL_STATUS0_HW          (DPE_BASE_HW + 0x050)
#define DVS_CTRL_STATUS2_HW          (DPE_BASE_HW + 0x058)
#define DVS_IRQ_STATUS_HW            (DPE_BASE_HW + 0x05C)
#define DVS_FRM_STATUS0_HW           (DPE_BASE_HW + 0x060)
#define DVS_FRM_STATUS1_HW           (DPE_BASE_HW + 0x064)
#define DVS_CUR_STATUS_HW            (DPE_BASE_HW + 0x070)
#define DVS_SRC_CTRL_HW              (DPE_BASE_HW + 0x074)
#define DVS_CRC_CTRL_HW              (DPE_BASE_HW + 0x080)
#define DVS_CRC_IN_HW                (DPE_BASE_HW + 0x08C)
#define DVS_DRAM_STA0_HW             (DPE_BASE_HW + 0x090)
#define DVS_DRAM_STA1_HW             (DPE_BASE_HW + 0x094)
#define DVS_DRAM_ULT_HW              (DPE_BASE_HW + 0x098)
#define DVS_DRAM_PITCH_HW            (DPE_BASE_HW + 0x09C)
#define DVS_SRC_00_HW                (DPE_BASE_HW + 0x100)
#define DVS_SRC_01_HW                (DPE_BASE_HW + 0x104)
#define DVS_SRC_02_HW                (DPE_BASE_HW + 0x108)
#define DVS_SRC_03_HW                (DPE_BASE_HW + 0x10C)
#define DVS_SRC_04_HW                (DPE_BASE_HW + 0x110)
#define DVS_SRC_05_L_FRM0_HW         (DPE_BASE_HW + 0x114)
#define DVS_SRC_06_L_FRM1_HW         (DPE_BASE_HW + 0x118)
#define DVS_SRC_07_L_FRM2_HW         (DPE_BASE_HW + 0x11C)
#define DVS_SRC_08_L_FRM3_HW         (DPE_BASE_HW + 0x120)
#define DVS_SRC_09_R_FRM0_HW         (DPE_BASE_HW + 0x124)
#define DVS_SRC_10_R_FRM1_HW         (DPE_BASE_HW + 0x128)
#define DVS_SRC_11_R_FRM2_HW         (DPE_BASE_HW + 0x12C)
#define DVS_SRC_12_R_FRM3_HW         (DPE_BASE_HW + 0x130)
//  #define DVS_SRC_13_L_VMAP0_HW        (DPE_BASE_HW + 0x134)
//  #define DVS_SRC_14_L_VMAP1_HW        (DPE_BASE_HW + 0x138)
#define DVS_SRC_15_L_VMAP2_HW        (DPE_BASE_HW + 0x13C)
#define DVS_SRC_16_L_VMAP3_HW        (DPE_BASE_HW + 0x140)
#define DVS_SRC_17_R_VMAP0_HW        (DPE_BASE_HW + 0x144)
#define DVS_SRC_18_R_VMAP1_HW        (DPE_BASE_HW + 0x148)
#define DVS_SRC_19_R_VMAP2_HW        (DPE_BASE_HW + 0x14C)
#define DVS_SRC_20_R_VMAP3_HW        (DPE_BASE_HW + 0x150)
#define DVS_SRC_21_P4_L_DV_ADR_HW    (DPE_BASE_HW + 0x154)
#define DVS_SRC_26_OCCDV0_HW         (DPE_BASE_HW + 0x168)
#define DVS_SRC_27_OCCDV1_HW         (DPE_BASE_HW + 0x16C)
#define DVS_SRC_28_OCCDV2_HW         (DPE_BASE_HW + 0x170)
#define DVS_SRC_29_OCCDV3_HW         (DPE_BASE_HW + 0x174)
#define DVS_SRC_34_P4_R_DV_ADR_HW     (DPE_BASE_HW + 0x188)
#define DVS_SRC_42_OCCDV_EXT0_HW     (DPE_BASE_HW + 0x1A8)
#define DVS_SRC_43_OCCDV_EXT1_HW     (DPE_BASE_HW + 0x1AC)
#define DVS_SRC_44_OCCDV_EXT2_HW     (DPE_BASE_HW + 0x1B0)
#define DVS_SRC_45_OCCDV_EXT3_HW     (DPE_BASE_HW + 0x1B4)
#define DVS_SRC_46_HW              (DPE_BASE_HW + 0x1B8)
#define DVS_CRC_OUT_0_HW             (DPE_BASE_HW + 0x1C0)
#define DVS_CRC_OUT_1_HW             (DPE_BASE_HW + 0x1C4)
#define DVS_CRC_OUT_2_HW             (DPE_BASE_HW + 0x1C8)
#define DVS_CRC_OUT_3_HW             (DPE_BASE_HW + 0x1CC)
#define DVS_DRAM_SEC_HW              (DPE_BASE_HW + 0x1D0)
#define DVS_CTRL_RESERVED_HW         (DPE_BASE_HW + 0x2F8)
#define DVS_CTRL_ATPG_HW             (DPE_BASE_HW + 0x2FC)
#define DVS_ME_00_HW                 (DPE_BASE_HW + 0x300)
#define DVS_ME_01_HW                 (DPE_BASE_HW + 0x304)
#define DVS_ME_02_HW                 (DPE_BASE_HW + 0x308)
#define DVS_ME_03_HW                 (DPE_BASE_HW + 0x30C)
#define DVS_ME_04_HW                 (DPE_BASE_HW + 0x310)
#define DVS_ME_05_HW                 (DPE_BASE_HW + 0x314)
#define DVS_ME_06_HW                 (DPE_BASE_HW + 0x318)
#define DVS_ME_07_HW                 (DPE_BASE_HW + 0x31C)
#define DVS_ME_08_HW                 (DPE_BASE_HW + 0x320)
#define DVS_ME_09_HW                 (DPE_BASE_HW + 0x324)
#define DVS_ME_10_HW                 (DPE_BASE_HW + 0x328)
#define DVS_ME_11_HW                 (DPE_BASE_HW + 0x32C)
#define DVS_ME_12_HW                 (DPE_BASE_HW + 0x330)
#define DVS_ME_13_HW                 (DPE_BASE_HW + 0x334)
#define DVS_ME_14_HW                 (DPE_BASE_HW + 0x338)
#define DVS_ME_15_HW                 (DPE_BASE_HW + 0x33C)
#define DVS_ME_16_HW                 (DPE_BASE_HW + 0x340)
#define DVS_ME_17_HW                 (DPE_BASE_HW + 0x344)
#define DVS_ME_18_HW                 (DPE_BASE_HW + 0x348)
#define DVS_ME_19_HW                 (DPE_BASE_HW + 0x34C)
#define DVS_ME_20_HW                 (DPE_BASE_HW + 0x350)
#define DVS_ME_21_HW                 (DPE_BASE_HW + 0x354)
#define DVS_ME_22_HW                 (DPE_BASE_HW + 0x358)
#define DVS_ME_23_HW                 (DPE_BASE_HW + 0x35C)
#define DVS_ME_24_HW                 (DPE_BASE_HW + 0x360)
#define DVS_ME_25_HW                 (DPE_BASE_HW + 0x364)
#define DVS_ME_26_HW                 (DPE_BASE_HW + 0x368)
#define DVS_ME_27_HW                 (DPE_BASE_HW + 0x36C)
#define DVS_ME_28_HW                 (DPE_BASE_HW + 0x370)
#define DVS_ME_29_HW                 (DPE_BASE_HW + 0x374)
#define DVS_ME_30_HW                 (DPE_BASE_HW + 0x378)
#define DVS_ME_31_HW                 (DPE_BASE_HW + 0x37C)
#define DVS_ME_32_HW                 (DPE_BASE_HW + 0x380)
#define DVS_ME_33_HW                 (DPE_BASE_HW + 0x384)
#define DVS_ME_34_HW                 (DPE_BASE_HW + 0x388)
#define DVS_ME_35_HW                 (DPE_BASE_HW + 0x38C)
#define DVS_ME_36_HW                 (DPE_BASE_HW + 0x390)
#define DVS_ME_37_HW                 (DPE_BASE_HW + 0x394)
#define DVS_ME_38_HW                 (DPE_BASE_HW + 0x398)
#define DVS_ME_39_HW                 (DPE_BASE_HW + 0x39C)
#define DVS_DEBUG_HW                 (DPE_BASE_HW + 0x3F4)
#define DVS_ME_RESERVED_HW           (DPE_BASE_HW + 0x3F8)
#define DVS_ME_ATPG_HW               (DPE_BASE_HW + 0x3FC)
#define DVS_ME_40_HW                 (DPE_BASE_HW + 0x400)
#define DVS_ME_41_HW                 (DPE_BASE_HW + 0x404)
#define DVS_ME_42_HW                 (DPE_BASE_HW + 0x408)
#define DVS_ME_43_HW                 (DPE_BASE_HW + 0x40C)
#define DVS_ME_44_HW                 (DPE_BASE_HW + 0x410)
#define DVS_ME_45_HW                 (DPE_BASE_HW + 0x414)
#define DVS_ME_46_HW                 (DPE_BASE_HW + 0x418)
#define DVS_ME_47_HW                 (DPE_BASE_HW + 0x41C)
#define DVS_ME_48_HW                 (DPE_BASE_HW + 0x420)
#define DVS_ME_49_HW                 (DPE_BASE_HW + 0x424)
#define DVS_ME_50_HW                 (DPE_BASE_HW + 0x428)
#define DVS_ME_51_HW                 (DPE_BASE_HW + 0x42C)
#define DVS_ME_52_HW                 (DPE_BASE_HW + 0x430)
#define DVS_ME_53_HW                 (DPE_BASE_HW + 0x434)
#define DVS_ME_54_HW                 (DPE_BASE_HW + 0x438)
#define DVS_ME_55_HW                 (DPE_BASE_HW + 0x43C)
#define DVS_ME_56_HW                 (DPE_BASE_HW + 0x440)
#define DVS_ME_57_HW                 (DPE_BASE_HW + 0x444)
#define DVS_ME_58_HW                 (DPE_BASE_HW + 0x448)
#define DVS_ME_59_HW                 (DPE_BASE_HW + 0x44C)
#define DVS_OCC_PQ_0_HW              (DPE_BASE_HW + 0x600)
#define DVS_OCC_PQ_1_HW              (DPE_BASE_HW + 0x604)
#define DVS_OCC_PQ_2_HW              (DPE_BASE_HW + 0x608)
#define DVS_OCC_PQ_3_HW              (DPE_BASE_HW + 0x60C)
#define DVS_OCC_PQ_4_HW              (DPE_BASE_HW + 0x610)
#define DVS_OCC_PQ_5_HW              (DPE_BASE_HW + 0x614)
#define DVS_OCC_PQ_10_HW             (DPE_BASE_HW + 0x628)
#define DVS_OCC_PQ_11_HW             (DPE_BASE_HW + 0x62C)
#define DVS_OCC_PQ_12_HW             (DPE_BASE_HW + 0x630)
#define DVS_OCC_ATPG_HW              (DPE_BASE_HW + 0x634)
#define DVS_OCC_HIST0_HW             (DPE_BASE_HW + 0x640)
#define DVS_OCC_HIST1_HW             (DPE_BASE_HW + 0x644)
#define DVS_OCC_HIST2_HW             (DPE_BASE_HW + 0x648)
#define DVS_OCC_HIST3_HW             (DPE_BASE_HW + 0x64C)
#define DVS_OCC_HIST4_HW             (DPE_BASE_HW + 0x650)
#define DVS_OCC_HIST5_HW             (DPE_BASE_HW + 0x654)
#define DVS_OCC_HIST6_HW             (DPE_BASE_HW + 0x658)
#define DVS_OCC_HIST7_HW             (DPE_BASE_HW + 0x65C)
#define DVS_OCC_HIST8_HW             (DPE_BASE_HW + 0x660)
#define DVS_OCC_HIST9_HW             (DPE_BASE_HW + 0x664)
#define DVS_OCC_HIST10_HW            (DPE_BASE_HW + 0x668)
#define DVS_OCC_HIST11_HW            (DPE_BASE_HW + 0x66C)
#define DVS_OCC_HIST12_HW            (DPE_BASE_HW + 0x670)
#define DVS_OCC_HIST13_HW            (DPE_BASE_HW + 0x674)
#define DVS_OCC_HIST14_HW            (DPE_BASE_HW + 0x678)
#define DVS_OCC_HIST15_HW            (DPE_BASE_HW + 0x67C)
#define DVS_OCC_HIST16_HW            (DPE_BASE_HW + 0x680)
#define DVS_OCC_HIST17_HW            (DPE_BASE_HW + 0x684)
#define DVS_OCC_HIST18_HW            (DPE_BASE_HW + 0x688)
#define DVP_CTRL00_HW                (DPE_BASE_HW + 0x800)
#define DVP_CTRL01_HW                (DPE_BASE_HW + 0x804)
#define DVP_CTRL02_HW                (DPE_BASE_HW + 0x808)
#define DVP_CTRL03_HW                (DPE_BASE_HW + 0x80C)
#define DVP_CTRL04_HW                (DPE_BASE_HW + 0x810)
#define DVP_CTRL07_HW                (DPE_BASE_HW + 0x81C)
#define DVP_IRQ_00_HW                (DPE_BASE_HW + 0x840)
#define DVP_IRQ_01_HW                (DPE_BASE_HW + 0x844)
#define DVP_CTRL_STATUS0_HW          (DPE_BASE_HW + 0x850)
#define DVP_CTRL_STATUS1_HW          (DPE_BASE_HW + 0x854)
#define DVP_CTRL_STATUS2_HW          (DPE_BASE_HW + 0x858)
#define DVP_IRQ_STATUS_HW            (DPE_BASE_HW + 0x85C)
#define DVP_FRM_STATUS0_HW           (DPE_BASE_HW + 0x860)
#define DVP_FRM_STATUS2_HW           (DPE_BASE_HW + 0x868)
#define DVP_CUR_STATUS_HW            (DPE_BASE_HW + 0x870)
#define DVP_SRC_00_HW                (DPE_BASE_HW + 0x880)
#define DVP_SRC_01_HW                (DPE_BASE_HW + 0x884)
#define DVP_SRC_02_HW                (DPE_BASE_HW + 0x888)
#define DVP_SRC_03_HW                (DPE_BASE_HW + 0x88C)
#define DVP_SRC_04_HW                (DPE_BASE_HW + 0x890)
#define DVP_SRC_05_Y_FRM0_HW         (DPE_BASE_HW + 0x894)
#define DVP_SRC_06_Y_FRM1_HW         (DPE_BASE_HW + 0x898)
#define DVP_SRC_07_Y_FRM2_HW         (DPE_BASE_HW + 0x89C)
#define DVP_SRC_08_Y_FRM3_HW         (DPE_BASE_HW + 0x8A0)
#define DVP_SRC_09_C_FRM0_HW         (DPE_BASE_HW + 0x8A4)
#define DVP_SRC_10_C_FRM1_HW         (DPE_BASE_HW + 0x8A8)
#define DVP_SRC_11_C_FRM2_HW         (DPE_BASE_HW + 0x8AC)
#define DVP_SRC_12_C_FRM3_HW         (DPE_BASE_HW + 0x8B0)
#define DVP_SRC_13_OCCDV0_HW         (DPE_BASE_HW + 0x8B4)
#define DVP_SRC_14_OCCDV1_HW         (DPE_BASE_HW + 0x8B8)
#define DVP_SRC_15_OCCDV2_HW         (DPE_BASE_HW + 0x8BC)
#define DVP_SRC_16_OCCDV3_HW         (DPE_BASE_HW + 0x8C0)
#define DVP_SRC_17_CRM_HW            (DPE_BASE_HW + 0x8C4)
#define DVP_SRC_18_ASF_RMDV_HW       (DPE_BASE_HW + 0x8C8)
#define DVP_SRC_19_ASF_RDDV_HW       (DPE_BASE_HW + 0x8CC)
#define DVP_SRC_20_ASF_DV0_HW        (DPE_BASE_HW + 0x8D0)
#define DVP_SRC_21_ASF_DV1_HW        (DPE_BASE_HW + 0x8D4)
#define DVP_SRC_22_ASF_DV2_HW        (DPE_BASE_HW + 0x8D8)
#define DVP_SRC_23_ASF_DV3_HW        (DPE_BASE_HW + 0x8DC)
#define DVP_SRC_24_WMF_HFDV_HW       (DPE_BASE_HW + 0x8E0)
#define DVP_SRC_25_WMF_DV0_HW        (DPE_BASE_HW + 0x8E4)
#define DVP_SRC_26_WMF_DV1_HW        (DPE_BASE_HW + 0x8E8)
#define DVP_SRC_27_WMF_DV2_HW        (DPE_BASE_HW + 0x8EC)
#define DVP_SRC_28_WMF_DV3_HW        (DPE_BASE_HW + 0x8F0)
#define DVP_CORE_00_HW               (DPE_BASE_HW + 0x900)
#define DVP_CORE_01_HW               (DPE_BASE_HW + 0x904)
#define DVP_CORE_02_HW               (DPE_BASE_HW + 0x908)
#define DVP_CORE_03_HW               (DPE_BASE_HW + 0x90C)
#define DVP_CORE_04_HW               (DPE_BASE_HW + 0x910)
#define DVP_CORE_05_HW               (DPE_BASE_HW + 0x914)
#define DVP_CORE_06_HW               (DPE_BASE_HW + 0x918)
#define DVP_CORE_07_HW               (DPE_BASE_HW + 0x91C)
#define DVP_CORE_08_HW               (DPE_BASE_HW + 0x920)
#define DVP_CORE_09_HW               (DPE_BASE_HW + 0x924)
#define DVP_CORE_10_HW               (DPE_BASE_HW + 0x928)
#define DVP_CORE_11_HW               (DPE_BASE_HW + 0x92C)
#define DVP_CORE_12_HW               (DPE_BASE_HW + 0x930)
#define DVP_CORE_13_HW               (DPE_BASE_HW + 0x934)
#define DVP_CORE_14_HW               (DPE_BASE_HW + 0x938)
#define DVP_CORE_15_HW               (DPE_BASE_HW + 0x93C)
#define DVP_CORE_16_HW               (DPE_BASE_HW + 0x940)
#define DVP_SRC_CTRL_HW              (DPE_BASE_HW + 0x9F4)
#define DVP_CTRL_RESERVED_HW         (DPE_BASE_HW + 0x9F8)
#define DVP_CTRL_ATPG_HW             (DPE_BASE_HW + 0x9FC)
#define DVP_CRC_OUT_0_HW             (DPE_BASE_HW + 0xA00)
#define DVP_CRC_OUT_1_HW             (DPE_BASE_HW + 0xA04)
#define DVP_CRC_OUT_2_HW             (DPE_BASE_HW + 0xA08)
#define DVP_CRC_CTRL_HW              (DPE_BASE_HW + 0xA60)
#define DVP_CRC_OUT_HW               (DPE_BASE_HW + 0xA64)
#define DVP_CRC_IN_HW                (DPE_BASE_HW + 0xA6C)
#define DVP_DRAM_STA_HW              (DPE_BASE_HW + 0xA70)
#define DVP_DRAM_ULT_HW              (DPE_BASE_HW + 0xA74)
#define DVP_DRAM_PITCH_HW            (DPE_BASE_HW + 0xA78)
#define DVP_CORE_CRC_IN_HW           (DPE_BASE_HW + 0xA8C)
#define DVP_EXT_SRC_13_OCCDV0_HW     (DPE_BASE_HW + 0xBB4)
#define DVP_EXT_SRC_14_OCCDV1_HW     (DPE_BASE_HW + 0xBB8)
#define DVP_EXT_SRC_15_OCCDV2_HW     (DPE_BASE_HW + 0xBBC)
#define DVP_EXT_SRC_16_OCCDV3_HW     (DPE_BASE_HW + 0xBC0)
#define DVP_EXT_SRC_18_ASF_RMDV_HW   (DPE_BASE_HW + 0xBC8)
#define DVP_EXT_SRC_19_ASF_RDDV_HW   (DPE_BASE_HW + 0xBCC)
#define DVP_EXT_SRC_20_ASF_DV0_HW    (DPE_BASE_HW + 0xBD0)
#define DVP_EXT_SRC_21_ASF_DV1_HW    (DPE_BASE_HW + 0xBD4)
#define DVP_EXT_SRC_22_ASF_DV2_HW    (DPE_BASE_HW + 0xBD8)
#define DVP_EXT_SRC_23_ASF_DV3_HW    (DPE_BASE_HW + 0xBDC)
/*SW Access Registers : using mapped base address from DTS*/
#define DVS_CTRL00_REG               (ISP_DPE_BASE)
#define DVS_CTRL01_REG               (ISP_DPE_BASE + 0x004)
#define DVS_CTRL02_REG               (ISP_DPE_BASE + 0x008)
#define DVS_CTRL03_REG               (ISP_DPE_BASE + 0x00C)
#define DVS_CTRL06_REG               (ISP_DPE_BASE + 0x018)
#define DVS_CTRL07_REG               (ISP_DPE_BASE + 0x01C)
#define DVS_IRQ_00_REG               (ISP_DPE_BASE + 0x040)
#define DVS_CTRL_STATUS0_REG         (ISP_DPE_BASE + 0x050)
#define DVS_CTRL_STATUS2_REG         (ISP_DPE_BASE + 0x058)
#define DVS_IRQ_STATUS_REG           (ISP_DPE_BASE + 0x05C)
#define DVS_FRM_STATUS0_REG          (ISP_DPE_BASE + 0x060)
#define DVS_FRM_STATUS1_REG          (ISP_DPE_BASE + 0x064)
#define DVS_CUR_STATUS_REG           (ISP_DPE_BASE + 0x070)
#define DVS_SRC_CTRL_REG             (ISP_DPE_BASE + 0x074)
#define DVS_CRC_CTRL_REG             (ISP_DPE_BASE + 0x080)
#define DVS_CRC_IN_REG               (ISP_DPE_BASE + 0x08C)
#define DVS_DRAM_STA0_REG            (ISP_DPE_BASE + 0x090)
#define DVS_DRAM_STA1_REG            (ISP_DPE_BASE + 0x094)
#define DVS_DRAM_ULT_REG             (ISP_DPE_BASE + 0x098)
#define DVS_DRAM_PITCH_REG           (ISP_DPE_BASE + 0x09C)
#define DVS_SRC_00_REG               (ISP_DPE_BASE + 0x100)
#define DVS_SRC_01_REG               (ISP_DPE_BASE + 0x104)
#define DVS_SRC_02_REG               (ISP_DPE_BASE + 0x108)
#define DVS_SRC_03_REG               (ISP_DPE_BASE + 0x10C)
#define DVS_SRC_04_REG               (ISP_DPE_BASE + 0x110)
#define DVS_SRC_05_L_FRM0_REG        (ISP_DPE_BASE + 0x114)
#define DVS_SRC_06_L_FRM1_REG        (ISP_DPE_BASE + 0x118)
#define DVS_SRC_07_L_FRM2_REG        (ISP_DPE_BASE + 0x11C)
#define DVS_SRC_08_L_FRM3_REG        (ISP_DPE_BASE + 0x120)
#define DVS_SRC_09_R_FRM0_REG        (ISP_DPE_BASE + 0x124)
#define DVS_SRC_10_R_FRM1_REG        (ISP_DPE_BASE + 0x128)
#define DVS_SRC_11_R_FRM2_REG        (ISP_DPE_BASE + 0x12C)
#define DVS_SRC_12_R_FRM3_REG        (ISP_DPE_BASE + 0x130)
#define DVS_SRC_13_L_VMAP0_REG       (ISP_DPE_BASE + 0x134)
#define DVS_SRC_14_L_VMAP1_REG       (ISP_DPE_BASE + 0x138)
#define DVS_SRC_15_L_VMAP2_REG       (ISP_DPE_BASE + 0x13C)
#define DVS_SRC_16_L_VMAP3_REG       (ISP_DPE_BASE + 0x140)
#define DVS_SRC_17_R_VMAP0_REG       (ISP_DPE_BASE + 0x144)
#define DVS_SRC_18_R_VMAP1_REG       (ISP_DPE_BASE + 0x148)
#define DVS_SRC_19_R_VMAP2_REG       (ISP_DPE_BASE + 0x14C)
#define DVS_SRC_20_R_VMAP3_REG       (ISP_DPE_BASE + 0x150)
#define DVS_SRC_21_P4_L_DV_ADR_REG    (ISP_DPE_BASE + 0x154)
#define DVS_SRC_26_OCCDV0_REG        (ISP_DPE_BASE + 0x168)
#define DVS_SRC_27_OCCDV1_REG        (ISP_DPE_BASE + 0x16C)
#define DVS_SRC_28_OCCDV2_REG        (ISP_DPE_BASE + 0x170)
#define DVS_SRC_29_OCCDV3_REG        (ISP_DPE_BASE + 0x174)
#define DVS_SRC_34_P4_R_DV_ADR_REG    (ISP_DPE_BASE + 0x188)
#define DVS_SRC_42_OCCDV_EXT0_REG    (ISP_DPE_BASE + 0x1A8)
#define DVS_SRC_43_OCCDV_EXT1_REG    (ISP_DPE_BASE + 0x1AC)
#define DVS_SRC_44_OCCDV_EXT2_REG    (ISP_DPE_BASE + 0x1B0)
#define DVS_SRC_45_OCCDV_EXT3_REG    (ISP_DPE_BASE + 0x1B4)
#define DVS_SRC_46_REG    (ISP_DPE_BASE + 0x1B8)
#define DVS_CRC_OUT_0_REG            (ISP_DPE_BASE + 0x1C0)
#define DVS_CRC_OUT_1_REG            (ISP_DPE_BASE + 0x1C4)
#define DVS_CRC_OUT_2_REG            (ISP_DPE_BASE + 0x1C8)
#define DVS_CRC_OUT_3_REG            (ISP_DPE_BASE + 0x1CC)
#define DVS_DRAM_SEC_REG             (ISP_DPE_BASE + 0x1D0)
#define DVS_CTRL_RESERVED_REG        (ISP_DPE_BASE + 0x2F8)
#define DVS_CTRL_ATPG_REG            (ISP_DPE_BASE + 0x2FC)
#define DVS_ME_00_REG                (ISP_DPE_BASE + 0x300)
#define DVS_ME_01_REG                (ISP_DPE_BASE + 0x304)
#define DVS_ME_02_REG                (ISP_DPE_BASE + 0x308)
#define DVS_ME_03_REG                (ISP_DPE_BASE + 0x30C)
#define DVS_ME_04_REG                (ISP_DPE_BASE + 0x310)
#define DVS_ME_06_REG                (ISP_DPE_BASE + 0x318)
#define DVS_ME_07_REG                (ISP_DPE_BASE + 0x31C)
#define DVS_ME_08_REG                (ISP_DPE_BASE + 0x320)
#define DVS_ME_09_REG                (ISP_DPE_BASE + 0x324)
#define DVS_ME_10_REG                (ISP_DPE_BASE + 0x328)
#define DVS_ME_11_REG                (ISP_DPE_BASE + 0x32C)
#define DVS_ME_12_REG                (ISP_DPE_BASE + 0x330)
#define DVS_ME_13_REG                (ISP_DPE_BASE + 0x334)
#define DVS_ME_14_REG                (ISP_DPE_BASE + 0x338)
#define DVS_ME_15_REG                (ISP_DPE_BASE + 0x33C)
#define DVS_ME_16_REG                (ISP_DPE_BASE + 0x340)
#define DVS_ME_17_REG                (ISP_DPE_BASE + 0x344)
#define DVS_ME_18_REG                (ISP_DPE_BASE + 0x348)
#define DVS_ME_19_REG                (ISP_DPE_BASE + 0x34C)
#define DVS_ME_20_REG                (ISP_DPE_BASE + 0x350)
#define DVS_ME_21_REG                (ISP_DPE_BASE + 0x354)
#define DVS_ME_22_REG                (ISP_DPE_BASE + 0x358)
#define DVS_ME_23_REG                (ISP_DPE_BASE + 0x35C)
#define DVS_ME_24_REG                (ISP_DPE_BASE + 0x360)
#define DVS_ME_25_REG                (ISP_DPE_BASE + 0x364)
#define DVS_ME_26_REG                (ISP_DPE_BASE + 0x368)
#define DVS_ME_27_REG                (ISP_DPE_BASE + 0x36C)
#define DVS_ME_28_REG                (ISP_DPE_BASE + 0x370)
#define DVS_ME_29_REG                (ISP_DPE_BASE + 0x374)
#define DVS_ME_30_REG                (ISP_DPE_BASE + 0x378)
#define DVS_ME_31_REG                (ISP_DPE_BASE + 0x37C)
#define DVS_ME_32_REG                (ISP_DPE_BASE + 0x380)
#define DVS_ME_33_REG                (ISP_DPE_BASE + 0x384)
#define DVS_ME_34_REG                (ISP_DPE_BASE + 0x388)
#define DVS_ME_35_REG                (ISP_DPE_BASE + 0x38C)
#define DVS_ME_36_REG                (ISP_DPE_BASE + 0x390)
#define DVS_ME_37_REG                (ISP_DPE_BASE + 0x394)
#define DVS_ME_38_REG                (ISP_DPE_BASE + 0x398)
#define DVS_ME_39_REG                (ISP_DPE_BASE + 0x39C)
#define DVS_DEBUG_REG                (ISP_DPE_BASE + 0x3F4)
#define DVS_ME_RESERVED_REG          (ISP_DPE_BASE + 0x3F8)
#define DVS_ME_ATPG_REG              (ISP_DPE_BASE + 0x3FC)
#define DVS_ME_40_REG                (ISP_DPE_BASE + 0x400)
#define DVS_ME_41_REG                (ISP_DPE_BASE + 0x404)
#define DVS_OCC_PQ_0_REG             (ISP_DPE_BASE + 0x3A0)
#define DVS_OCC_PQ_1_REG             (ISP_DPE_BASE + 0x3A4)
#define DVS_OCC_PQ_2_REG             (ISP_DPE_BASE + 0x3A8)
#define DVS_OCC_PQ_3_REG             (ISP_DPE_BASE + 0x3AC)
#define DVS_OCC_PQ_4_REG             (ISP_DPE_BASE + 0x3B0)
#define DVS_OCC_PQ_5_REG             (ISP_DPE_BASE + 0x3B4)
#define DVS_OCC_PQ_6_REG             (ISP_DPE_BASE + 0x3B8)
#define DVS_OCC_PQ_7_REG             (ISP_DPE_BASE + 0x3BC)
#define DVS_OCC_PQ_8_REG             (ISP_DPE_BASE + 0x3C0)
#define DVS_OCC_PQ_9_REG             (ISP_DPE_BASE + 0x3C4)
#define DVS_OCC_PQ_10_REG            (ISP_DPE_BASE + 0x3C8)
#define DVS_OCC_PQ_11_REG            (ISP_DPE_BASE + 0x3CC)
#define DVS_OCC_ATPG_REG             (ISP_DPE_BASE + 0x3D0)
#define DVP_CTRL00_REG               (ISP_DPE_BASE + 0x800)
#define DVP_CTRL01_REG               (ISP_DPE_BASE + 0x804)
#define DVP_CTRL02_REG               (ISP_DPE_BASE + 0x808)
#define DVP_CTRL03_REG               (ISP_DPE_BASE + 0x80C)
#define DVP_CTRL04_REG               (ISP_DPE_BASE + 0x810)
#define DVP_CTRL07_REG               (ISP_DPE_BASE + 0x81C)
#define DVP_IRQ_00_REG               (ISP_DPE_BASE + 0x840)
#define DVP_IRQ_01_REG               (ISP_DPE_BASE + 0x844)
#define DVP_CTRL_STATUS0_REG         (ISP_DPE_BASE + 0x850)
#define DVP_CTRL_STATUS1_REG         (ISP_DPE_BASE + 0x854)
#define DVP_CTRL_STATUS2_REG         (ISP_DPE_BASE + 0x858)
#define DVP_IRQ_STATUS_REG           (ISP_DPE_BASE + 0x85C)
#define DVP_FRM_STATUS0_REG          (ISP_DPE_BASE + 0x860)
#define DVP_FRM_STATUS2_REG          (ISP_DPE_BASE + 0x868)
#define DVP_CUR_STATUS_REG           (ISP_DPE_BASE + 0x870)
#define DVP_SRC_00_REG               (ISP_DPE_BASE + 0x880)
#define DVP_SRC_01_REG               (ISP_DPE_BASE + 0x884)
#define DVP_SRC_02_REG               (ISP_DPE_BASE + 0x888)
#define DVP_SRC_03_REG               (ISP_DPE_BASE + 0x88C)
#define DVP_SRC_04_REG               (ISP_DPE_BASE + 0x890)
#define DVP_SRC_05_Y_FRM0_REG        (ISP_DPE_BASE + 0x894)
#define DVP_SRC_06_Y_FRM1_REG        (ISP_DPE_BASE + 0x898)
#define DVP_SRC_07_Y_FRM2_REG        (ISP_DPE_BASE + 0x89C)
#define DVP_SRC_08_Y_FRM3_REG        (ISP_DPE_BASE + 0x8A0)
#define DVP_SRC_09_C_FRM0_REG        (ISP_DPE_BASE + 0x8A4)
#define DVP_SRC_10_C_FRM1_REG        (ISP_DPE_BASE + 0x8A8)
#define DVP_SRC_11_C_FRM2_REG        (ISP_DPE_BASE + 0x8AC)
#define DVP_SRC_12_C_FRM3_REG        (ISP_DPE_BASE + 0x8B0)
#define DVP_SRC_13_OCCDV0_REG        (ISP_DPE_BASE + 0x8B4)
#define DVP_SRC_14_OCCDV1_REG        (ISP_DPE_BASE + 0x8B8)
#define DVP_SRC_15_OCCDV2_REG        (ISP_DPE_BASE + 0x8BC)
#define DVP_SRC_16_OCCDV3_REG        (ISP_DPE_BASE + 0x8C0)
#define DVP_SRC_17_CRM_REG           (ISP_DPE_BASE + 0x8C4)
#define DVP_SRC_18_ASF_RMDV_REG      (ISP_DPE_BASE + 0x8C8)
#define DVP_SRC_19_ASF_RDDV_REG      (ISP_DPE_BASE + 0x8CC)
#define DVP_SRC_20_ASF_DV0_REG       (ISP_DPE_BASE + 0x8D0)
#define DVP_SRC_21_ASF_DV1_REG       (ISP_DPE_BASE + 0x8D4)
#define DVP_SRC_22_ASF_DV2_REG       (ISP_DPE_BASE + 0x8D8)
#define DVP_SRC_23_ASF_DV3_REG       (ISP_DPE_BASE + 0x8DC)
#define DVP_SRC_24_WMF_HFDV_REG      (ISP_DPE_BASE + 0x8E0)
#define DVP_SRC_25_WMF_DV0_REG       (ISP_DPE_BASE + 0x8E4)
#define DVP_SRC_26_WMF_DV1_REG       (ISP_DPE_BASE + 0x8E8)
#define DVP_SRC_27_WMF_DV2_REG       (ISP_DPE_BASE + 0x8EC)
#define DVP_SRC_28_WMF_DV3_REG       (ISP_DPE_BASE + 0x8F0)
#define DVP_CORE_00_REG              (ISP_DPE_BASE + 0x900)
#define DVP_CORE_01_REG              (ISP_DPE_BASE + 0x904)
#define DVP_CORE_02_REG              (ISP_DPE_BASE + 0x908)
#define DVP_CORE_03_REG              (ISP_DPE_BASE + 0x90C)
#define DVP_CORE_04_REG              (ISP_DPE_BASE + 0x910)
#define DVP_CORE_05_REG              (ISP_DPE_BASE + 0x914)
#define DVP_CORE_06_REG              (ISP_DPE_BASE + 0x918)
#define DVP_CORE_07_REG              (ISP_DPE_BASE + 0x91C)
#define DVP_CORE_08_REG              (ISP_DPE_BASE + 0x920)
#define DVP_CORE_09_REG              (ISP_DPE_BASE + 0x924)
#define DVP_CORE_10_REG              (ISP_DPE_BASE + 0x928)
#define DVP_CORE_11_REG              (ISP_DPE_BASE + 0x92C)
#define DVP_CORE_12_REG              (ISP_DPE_BASE + 0x930)
#define DVP_CORE_13_REG              (ISP_DPE_BASE + 0x934)
#define DVP_CORE_14_REG              (ISP_DPE_BASE + 0x938)
#define DVP_CORE_15_REG              (ISP_DPE_BASE + 0x93C)
#define DVP_CORE_16_REG              (ISP_DPE_BASE + 0x940)
#define DVP_SRC_CTRL_REG             (ISP_DPE_BASE + 0x9F4)
#define DVP_CTRL_RESERVED_REG        (ISP_DPE_BASE + 0x9F8)
#define DVP_CTRL_ATPG_REG            (ISP_DPE_BASE + 0x9FC)
#define DVP_CRC_OUT_0_REG            (ISP_DPE_BASE + 0xA00)
#define DVP_CRC_OUT_1_REG            (ISP_DPE_BASE + 0xA04)
#define DVP_CRC_OUT_2_REG            (ISP_DPE_BASE + 0xA08)
#define DVP_CRC_CTRL_REG             (ISP_DPE_BASE + 0xA60)
#define DVP_CRC_OUT_REG              (ISP_DPE_BASE + 0xA64)
#define DVP_CRC_IN_REG               (ISP_DPE_BASE + 0xA6C)
#define DVP_DRAM_STA_REG             (ISP_DPE_BASE + 0xA70)
#define DVP_DRAM_ULT_REG             (ISP_DPE_BASE + 0xA74)
#define DVP_DRAM_PITCH_REG           (ISP_DPE_BASE + 0xA78)
#define DVP_CORE_CRC_IN_REG          (ISP_DPE_BASE + 0xA8C)
#define DVP_EXT_SRC_13_OCCDV0_REG    (ISP_DPE_BASE + 0xBB4)
#define DVP_EXT_SRC_14_OCCDV1_REG    (ISP_DPE_BASE + 0xBB8)
#define DVP_EXT_SRC_15_OCCDV2_REG    (ISP_DPE_BASE + 0xBBC)
#define DVP_EXT_SRC_16_OCCDV3_REG    (ISP_DPE_BASE + 0xBC0)
#define DVP_EXT_SRC_18_ASF_RMDV_REG  (ISP_DPE_BASE + 0xBC8)
#define DVP_EXT_SRC_19_ASF_RDDV_REG  (ISP_DPE_BASE + 0xBCC)
#define DVP_EXT_SRC_20_ASF_DV0_REG   (ISP_DPE_BASE + 0xBD0)
#define DVP_EXT_SRC_21_ASF_DV1_REG   (ISP_DPE_BASE + 0xBD4)
#define DVP_EXT_SRC_22_ASF_DV2_REG   (ISP_DPE_BASE + 0xBD8)
#define DVP_EXT_SRC_23_ASF_DV3_REG   (ISP_DPE_BASE + 0xBDC)


void checkSumDump(DPEParamV4L2& c) {
  for (int i = 0; i < CHECKSUM_BUFSIZE; i++)
    LOG_INF("%s: __checkBuffer1[%d]  %#x  %#x  %#x  %#x", __FUNCTION__, i,
              c.__checkBuffer1[i][0], c.__checkBuffer1[i][1],
              c.__checkBuffer1[i][2], c.__checkBuffer1[i][3]);
  //
  LOG_INF("%s: __checksum1=%#x, __checksum2=%#x, __checksum3=%#x, "
            "__checksum4=%#x, __checksum5=%#x, __checksum6=%#x",
            __FUNCTION__, c.__checksum1, c.__checksum2, c.__checksum3,
            c.__checksum4, c.__checksum5, c.__checksum6);
  //
  for (int i = 0; i < CHECKSUM_BUFSIZE; i++)
    LOG_INF("%s: __checkBuffer2[%d]  %#x  %#x  %#x  %#x", __FUNCTION__, i,
              c.__checkBuffer2[i][0], c.__checkBuffer2[i][1],
              c.__checkBuffer2[i][2], c.__checkBuffer2[i][3]);
}

bool isValidCookie(DPEParamV4L2& c) {
  if (__builtin_expect(c.__checksum1 != COOKIE_CHECKSUM1, false)) {
    LOG_INF("checksum doesn't match, expected,real=%#x, %#x",
              COOKIE_CHECKSUM1, c.__checksum1);
    return false;
  }
  if (__builtin_expect(c.__checksum2 != COOKIE_CHECKSUM2, false)) {
    LOG_INF("checksum doesn't match, expected,real=%#x, %#x",
              COOKIE_CHECKSUM2, c.__checksum2);
    return false;
  }
  if (__builtin_expect(c.__checksum3 != COOKIE_CHECKSUM3, false)) {
    LOG_INF("checksum doesn't match, expected,real=%#x, %#x",
              COOKIE_CHECKSUM3, c.__checksum3);
    return false;
  }
  if (__builtin_expect(c.__checksum4 != COOKIE_CHECKSUM4, false)) {
    LOG_INF("checksum doesn't match, expected,real=%#x, %#x",
              COOKIE_CHECKSUM4, c.__checksum4);
    return false;
  }
  if (__builtin_expect(c.__checksum5 != COOKIE_CHECKSUM5, false)) {
    LOG_INF("checksum doesn't match, expected,real=%#x, %#x",
              COOKIE_CHECKSUM5, c.__checksum5);
    return false;
  }
  if (__builtin_expect(c.__checksum6 != COOKIE_CHECKSUM6, false)) {
    LOG_INF("checksum doesn't match, expected,real=%#x, %#x",
              COOKIE_CHECKSUM6, c.__checksum6);
    return false;
  }
  return true;
}

DPEV4L2Stream::DPEV4L2Stream() {}

DPEV4L2Stream::~DPEV4L2Stream() {
  uninit();
}

DPEV4L2Stream* DPEV4L2Stream::createInstance() {
  return new DPEV4L2Stream();
}

MBOOL
DPEV4L2Stream::init() {
  LOG_INF("DPEV4L2Stream::init start 1\n");
  MBOOL bRet = MTRUE;
  // open device
  // if((mVideoFd = open_device("dev/video10", 0)) >= 0)
  if (-1 != v4l2_find_video_open_dev()) {
    g_DPEumpEnable = property_get_int32("vendor.camera.dpe.dumpreg.en", 0);
    // stream on;
    LOG_INF("DPE Stream ON...");
    ioctl(mVideoFd, VIDIOC_STREAMON);
    // start to run deque thread
    if (mDequeThread == NULL) {
      mDequeThread = make_shared<DequeThread> (mVideoFd);
      mDequeThread->run();
    }
  } else {
    LOG_INF("ERROR : DPE Stream OFF...");
    uninit();
    bRet = MFALSE;
  }
  // g_DPEumpEnable = 1;
  // DVGF_Frame_cnt = 0;
  mInitState = bRet;
  LOG_INF("DPEV4L2Stream::init end 2\n");
  // sem_init(&mDequeThread->mEnque, 0, 1);

  return bRet;
}

MBOOL DPEV4L2Stream::uninit() {
  LOG_INF("DPE uninit +");
  if (mDequeThread != NULL) {
    mDequeThread->signalStop();
    mDequeThread->join();
    // ::sem_destroy(&mDequeThread->mEnque);
    mDequeThread = NULL;
  }
  // Stream off
  if (mVideoFd >= 0) {
    LOG_INF("stream off...");
    ioctl(mVideoFd, VIDIOC_STREAMOFF);
    LOG_INF("close VideoFd...");
    close_device(mVideoFd);
    mVideoFd = -1;
  }
  mInitState = MFALSE;

  // DVGF_Frame_cnt = 0;
  LOG_INF("DPE uninit -");
  return MTRUE;
}

int DPEV4L2Stream::v4l2_query_cap(v4l2_capability* cap) {
  memset(cap, 0, sizeof(*cap));

  LOG_INF("v4l2_query_cap star\n");
  if (ioctl(mVideoFd, VIDIOC_QUERYCAP, cap) != 0) {
    LOG_INF("vidioc_querycap fail.");
    return -1;
  }

  LOG_INF("Driver Info:\n");
  LOG_INF("\tDriver name   : %s\n", cap->driver);
  LOG_INF("\tCard type     : %s\n", cap->card);
  LOG_INF("\tBus info      : %s\n", cap->bus_info);
  LOG_INF("\tDriver version: %d.%d.%d\n", cap->version >> 16,
          (cap->version >> 8) & 0xff, cap->version & 0xff);
  LOG_INF("\tCapabilities  : 0x%08X\n", cap->capabilities);

  return 0;
}

int DPEV4L2Stream::v4l2_find_video_open_dev() {
  int ret;
  char path[MAX_PATH_SIZE];
  struct v4l2_capability cap;

  LOG_INF("v4l2_find_video_open_dev star\n");
  // change original search range from 64 to 256

  for (int i = 0; i < DEV_VIDEO_MAX_COUNT; i++) {
    ret = snprintf(path, MAX_PATH_SIZE, "/dev/video%d", i);

    if (ret < 0 || ret >= MAX_PATH_SIZE) {
      continue;
    }

    mVideoFd = open(path, O_RDWR | O_NONBLOCK | O_CLOEXEC);

    if (mVideoFd != -1 && v4l2_query_cap(&cap) != -1) {
      if (!strncmp((const char*)cap.driver, DPE_DEV_NAME,
        sizeof(cap.driver))) {
        LOG_INF("Find \'%s\' in \'%s\'\n", cap.driver, path);
        return 0;
      }
    }

    if (mVideoFd >= 0) {
      close(mVideoFd);
      mVideoFd = -1;
    }
  }
err:
  return -1;
}

int DPEV4L2Stream::open_device(const char* deviceName, int nonBlock) {
  LOG_INF("open_device : %s, non_block =%d", deviceName, nonBlock);

  struct stat st;
  if (-1 == stat(deviceName, &st)) {
    LOG_INF("Cannot identify '%s': %d, %s",
                deviceName, errno, strerror(errno));
    return -1;
  }

  if (!S_ISCHR(st.st_mode)) {
    LOG_INF("\t-%s is no devicen", deviceName);
    return -1;
  }

  mVideoFd =
      open(deviceName, O_RDWR /* required */ | (nonBlock ? O_NONBLOCK : 0), 0);
  if (mVideoFd < 0) {
    LOG_INF("Cannot open '%s': %d, %s", deviceName, errno, strerror(errno));
    return -1;
  }
  return mVideoFd;
}

void DPEV4L2Stream::close_device(int fd) {
  if (-1 == close(fd)) {
    LOG_INF("close error %d, %s", errno, strerror(errno));
  } else {
    mVideoFd = -1;
  }
}

bool IsNddDump(DPEParamV4L2& pCtrlMeta,
                 NSCam::TuningUtils::INdd* ndd,
                 const TuningUtils::eCategory& Category,
                 const TuningUtils::NddData& NddData) {
  int nddret = MFALSE;

  LOG_INF("Star IS Ndd dump nddret:%d ,catregory(%d)", nddret, Category);

  auto& rNddData = *const_cast<TuningUtils::NddData*>(&NddData);

  nddret = ndd->query_file_path(Category, NSCam::TuningUtils::eModule::kREG_DPE,
                     rNddData, pCtrlMeta.ctrl_meta.nddfp);

  if (nddret) {
    LOG_INF("Get File path fail\n");
  }

  LOG_INF("End IS Ndd dump nddret:%d, pCtrlMeta->common.nddfn(%s) "
          "catregory(%d)!!",
          nddret, pCtrlMeta.ctrl_meta.nddfp, Category);

  return !nddret;
}

void R2DVSUpdateSize(DPEParamV4L2& enqueData , int _frm_width, int _frm_height,
  int _start_x_L, int _start_x_R, int _start_y, int _ext1_start_x_L,
  int _ext1_start_x_R, int _tile_num, int _pitch) {
  LOG_INF("[%s] 1 tile_num=%d\n", __FUNCTION__, _tile_num);

  enqueData.mDpeConfig.Dpe_DVSSettings.frm_width = _frm_width;
  enqueData.mDpeConfig.Dpe_DVSSettings.frm_height = _frm_height;
  enqueData.mDpeConfig.Dpe_DVSSettings.l_eng_start_x = _start_x_L;
  enqueData.mDpeConfig.Dpe_DVSSettings.ext1_eng_start_x_R = _start_x_R;
  enqueData.mDpeConfig.Dpe_DVSSettings.eng_start_y = _start_y;

  enqueData.mDpeConfig.Dpe_DVSSettings.eng_height =
  enqueData.mDpeConfig.Dpe_DVSSettings.frm_height -
  2 * enqueData.mDpeConfig.Dpe_DVSSettings.eng_start_y;
  enqueData.mDpeConfig.Dpe_DVSSettings.eng_width =
  enqueData.mDpeConfig.Dpe_DVSSettings.frm_width - \
  (enqueData.mDpeConfig.Dpe_DVSSettings.l_eng_start_x - \
  enqueData.mDpeConfig.Dpe_DVSSettings.r_eng_start_x);
  enqueData.mDpeConfig.Dpe_DVSSettings.occ_start_x =
  enqueData.mDpeConfig.Dpe_DVSSettings.l_eng_start_x;
  enqueData.mDpeConfig.Dpe_DVSSettings.occ_width =
  enqueData.mDpeConfig.Dpe_DVSSettings.eng_width - \
  (enqueData.mDpeConfig.Dpe_DVSSettings.l_eng_start_x - \
  enqueData.mDpeConfig.Dpe_DVSSettings.r_eng_start_x);

  LOG_INF("[%s]2 ---frame mode or intermediate tile _pitch = %d\n",
  __FUNCTION__, _pitch);
  LOG_INF("[%s]2 frm_width=%d, frm_height=%d\n",
  __FUNCTION__, enqueData.mDpeConfig.Dpe_DVSSettings.frm_width,
  enqueData.mDpeConfig.Dpe_DVSSettings.frm_height);
  LOG_INF("[%s]2 eng_width=%d, eng_height=%d\n", __FUNCTION__,
  enqueData.mDpeConfig.Dpe_DVSSettings.eng_width,
  enqueData.mDpeConfig.Dpe_DVSSettings.eng_height);
  LOG_INF("[%s]2 l_eng_start_x=%d, r_eng_start_x=%d, eng_start_y=%d\n",
  __FUNCTION__, enqueData.mDpeConfig.Dpe_DVSSettings.l_eng_start_x,
  enqueData.mDpeConfig.Dpe_DVSSettings.r_eng_start_x,
  enqueData.mDpeConfig.Dpe_DVSSettings.eng_start_y);
  LOG_INF("[%s]2 occ_width=%d, occ_start_x=%d\n", __FUNCTION__,
  enqueData.mDpeConfig.Dpe_DVSSettings.occ_width,
  enqueData.mDpeConfig.Dpe_DVSSettings.occ_start_x);
  LOG_INF("[%s]2 out_adj_width=%d, out_adj_height=%d\n", __FUNCTION__,
  enqueData.mDpeConfig.Dpe_DVSSettings.out_adj_width,
  enqueData.mDpeConfig.Dpe_DVSSettings.out_adj_height);


  if (_tile_num > 1) {
    // update ext1
    enqueData.mDpeConfig.Dpe_DVSSettings.ext1_eng_start_x_L = \
    enqueData.mDpeConfig.Dpe_DVSSettings.l_eng_start_x;
    enqueData.mDpeConfig.Dpe_DVSSettings.ext1_eng_start_x_R = \
    enqueData.mDpeConfig.Dpe_DVSSettings.r_eng_start_x;
    enqueData.mDpeConfig.Dpe_DVSSettings.ext1_occ_start_x = \
    enqueData.mDpeConfig.Dpe_DVSSettings.ext1_eng_start_x_L;
     LOG_INF("[%s]2-1 ext1_eng_start_x_L=%d, ext1_eng_start_x_R=%d\n",
     __FUNCTION__, enqueData.mDpeConfig.Dpe_DVSSettings.ext1_eng_start_x_L,
     enqueData.mDpeConfig.Dpe_DVSSettings.ext1_eng_start_x_R);

    // compute pitch
    int pitch_output = \
    _pitch - 2 * enqueData.mDpeConfig.Dpe_DVSSettings.ext1_occ_start_x;
    LOG_INF("[%s]2-1 pitch_output=%d, ext1_eng_start_x_R=%d\n",
    __FUNCTION__, pitch_output);

    enqueData.mDpeConfig.Dpe_DVSSettings.ext1_occ_width =
    enqueData.mDpeConfig.Dpe_DVSSettings.occ_width;  // duplicate
    // notice that here using normal start_x_l and r to compute ext1_eng_width
    // because ext1_start_x_l may be 0 such that eng_width
    // ==occ_width which we do not want
    enqueData.mDpeConfig.Dpe_DVSSettings.ext1_eng_width = \
    enqueData.mDpeConfig.Dpe_DVSSettings.occ_width + \
    (enqueData.mDpeConfig.Dpe_DVSSettings.l_eng_start_x - \
    enqueData.mDpeConfig.Dpe_DVSSettings.r_eng_start_x);
    LOG_INF("[%s]2-2 ext1_eng_width=%d\n", __FUNCTION__,
    enqueData.mDpeConfig.Dpe_DVSSettings.ext1_eng_width);
    // and ext1_frm_width is ext1_eng_width +
    // remainder head which is l_start_x - r_start_x
    enqueData.mDpeConfig.Dpe_DVSSettings.ext1_frm_width = \
    enqueData.mDpeConfig.Dpe_DVSSettings.ext1_eng_width + \
    (enqueData.mDpeConfig.Dpe_DVSSettings.ext1_eng_start_x_L - \
    enqueData.mDpeConfig.Dpe_DVSSettings.ext1_eng_start_x_R);
    LOG_INF("[%s]2-3 ext1_frm_width=%d\n", __FUNCTION__,
    enqueData.mDpeConfig.Dpe_DVSSettings.ext1_frm_width);

    // special mode ext1_l_eng_start_x = 0
    if (enqueData.mDpeConfig.Dpe_DVSSettings.l_eng_start_x == 0) {
      // update ext2
      enqueData.mDpeConfig.Dpe_DVSSettings.ext2_eng_start_x_L = 0;
      enqueData.mDpeConfig.Dpe_DVSSettings.ext2_eng_start_x_R = \
      enqueData.mDpeConfig.Dpe_DVSSettings.r_eng_start_x;  //  duplicate
      enqueData.mDpeConfig.Dpe_DVSSettings.ext2_occ_start_x = \
      enqueData.mDpeConfig.Dpe_DVSSettings.occ_start_x;  //  duplicate

      enqueData.mDpeConfig.Dpe_DVSSettings.ext2_occ_width = \
      pitch_output - (_tile_num - 1) * \
      enqueData.mDpeConfig.Dpe_DVSSettings.occ_width;
      // notice that here using normal ext1_start_x_l and
      // r to compute ext1_eng_width (assumed symmetric)
      enqueData.mDpeConfig.Dpe_DVSSettings.ext2_eng_width = \
      enqueData.mDpeConfig.Dpe_DVSSettings.ext2_occ_width + \
      enqueData.mDpeConfig.Dpe_DVSSettings.ext2_occ_start_x;
      enqueData.mDpeConfig.Dpe_DVSSettings.ext2_frm_width = \
      enqueData.mDpeConfig.Dpe_DVSSettings.ext2_eng_width + \
      (enqueData.mDpeConfig.Dpe_DVSSettings.ext2_eng_start_x_L - \
      enqueData.mDpeConfig.Dpe_DVSSettings.ext2_eng_start_x_R);
    } else {  // normal mode ext1_l_eng_start_x=l_eng_start_x
      // update ext2
      enqueData.mDpeConfig.Dpe_DVSSettings.ext2_eng_start_x_L = \
      enqueData.mDpeConfig.Dpe_DVSSettings.l_eng_start_x;  //  duplicate
      enqueData.mDpeConfig.Dpe_DVSSettings.ext2_eng_start_x_R = \
      enqueData.mDpeConfig.Dpe_DVSSettings.r_eng_start_x;  //  duplicate
      enqueData.mDpeConfig.Dpe_DVSSettings.ext2_occ_start_x = \
      enqueData.mDpeConfig.Dpe_DVSSettings.occ_start_x;  //  duplicate
      LOG_INF("[%s]2-4 ext2_eng_st_xL=%d,ext2_eng_stx_r =%d ,ext2occ_s_x =%d\n",
      __FUNCTION__, enqueData.mDpeConfig.Dpe_DVSSettings.ext2_eng_start_x_L,
      enqueData.mDpeConfig.Dpe_DVSSettings.ext2_eng_start_x_R,
      enqueData.mDpeConfig.Dpe_DVSSettings.ext2_occ_start_x);


      enqueData.mDpeConfig.Dpe_DVSSettings.ext2_occ_width = \
      pitch_output - (_tile_num - 1) * \
      enqueData.mDpeConfig.Dpe_DVSSettings.occ_width;
      LOG_INF("[%s]2-5 ext2_occ_width=%d, pitch_output =%d\n",
      __FUNCTION__, enqueData.mDpeConfig.Dpe_DVSSettings.ext2_occ_width,
      pitch_output);

      // notice that here using normal ext1_start_x_l and r to
      // compute ext1_eng_width (assumed symmetric)
      enqueData.mDpeConfig.Dpe_DVSSettings.ext2_eng_width = \
      enqueData.mDpeConfig.Dpe_DVSSettings.ext2_occ_width + \
      (enqueData.mDpeConfig.Dpe_DVSSettings.ext1_eng_start_x_L - \
      enqueData.mDpeConfig.Dpe_DVSSettings.ext1_eng_start_x_R);
      enqueData.mDpeConfig.Dpe_DVSSettings.ext2_frm_width = \
      enqueData.mDpeConfig.Dpe_DVSSettings.ext2_eng_width + \
      (enqueData.mDpeConfig.Dpe_DVSSettings.ext2_eng_start_x_L - \
      enqueData.mDpeConfig.Dpe_DVSSettings.ext2_eng_start_x_R);
      LOG_INF("[%s]2-6 ext2_eng_width=%d, ext2_frm_width =%d\n",
      __FUNCTION__, enqueData.mDpeConfig.Dpe_DVSSettings.ext2_eng_width,
      enqueData.mDpeConfig.Dpe_DVSSettings.ext2_frm_width);
    }
  }

    // adj size: actual HW used at final
    enqueData.mDpeConfig.Dpe_DVSSettings.out_adj_width = \
    (enqueData.mDpeConfig.Dpe_DVSSettings.out_adj_en == 1) ? \
    (enqueData.mDpeConfig.Dpe_DVSSettings.out_adj_width > \
    enqueData.mDpeConfig.Dpe_DVSSettings.occ_width) ? \
    enqueData.mDpeConfig.Dpe_DVSSettings.occ_width : \
    enqueData.mDpeConfig.Dpe_DVSSettings.out_adj_width \
    : enqueData.mDpeConfig.Dpe_DVSSettings.occ_width;
    enqueData.mDpeConfig.Dpe_DVSSettings.out_adj_height = \
    (enqueData.mDpeConfig.Dpe_DVSSettings.out_adj_en == 1) ? \
    (enqueData.mDpeConfig.Dpe_DVSSettings.out_adj_height > \
    enqueData.mDpeConfig.Dpe_DVSSettings.eng_height) ? \
    enqueData.mDpeConfig.Dpe_DVSSettings.eng_height : \
    enqueData.mDpeConfig.Dpe_DVSSettings.out_adj_height \
    : enqueData.mDpeConfig.Dpe_DVSSettings.eng_height;

  // ext size
  if (_tile_num > 1) {
    enqueData.mDpeConfig.Dpe_DVSSettings.ext1_out_adj_width = \
    enqueData.mDpeConfig.Dpe_DVSSettings.out_adj_width;  //  duplicate

    enqueData.mDpeConfig.Dpe_DVSSettings.ext2_out_adj_width = \
    (enqueData.mDpeConfig.Dpe_DVSSettings.out_adj_en == 1) ? \
    (enqueData.mDpeConfig.Dpe_DVSSettings.ext2_out_adj_width > \
    enqueData.mDpeConfig.Dpe_DVSSettings.ext2_occ_width) ? \
    enqueData.mDpeConfig.Dpe_DVSSettings.ext2_occ_width
    : enqueData.mDpeConfig.Dpe_DVSSettings.ext2_out_adj_width
    : enqueData.mDpeConfig.Dpe_DVSSettings.ext2_occ_width;
  }

  LOG_INF("[%s]3 ---frame mode or intermediate tile\n", __FUNCTION__);
  LOG_INF("[%s]3 frm_width=%d, frm_height=%d\n", __FUNCTION__,
  enqueData.mDpeConfig.Dpe_DVSSettings.frm_width,
  enqueData.mDpeConfig.Dpe_DVSSettings.frm_height);
  LOG_INF("[%s]3 eng_width=%d, eng_height=%d\n", __FUNCTION__,
  enqueData.mDpeConfig.Dpe_DVSSettings.eng_width,
  enqueData.mDpeConfig.Dpe_DVSSettings.eng_height);
  LOG_INF("[%s]3 l_eng_start_x=%d, r_eng_start_x=%d, eng_start_y=%d\n",
  __FUNCTION__, enqueData.mDpeConfig.Dpe_DVSSettings.l_eng_start_x,
  enqueData.mDpeConfig.Dpe_DVSSettings.r_eng_start_x,
  enqueData.mDpeConfig.Dpe_DVSSettings.eng_start_y);
  LOG_INF("[%s]3 occ_width=%d, occ_start_x=%d\n", __FUNCTION__,
  enqueData.mDpeConfig.Dpe_DVSSettings.occ_width,
  enqueData.mDpeConfig.Dpe_DVSSettings.occ_start_x);
  LOG_INF("[%s]3 out_adj_width=%d, out_adj_height=%d\n", __FUNCTION__,
  enqueData.mDpeConfig.Dpe_DVSSettings.out_adj_width,
  enqueData.mDpeConfig.Dpe_DVSSettings.out_adj_height);

  if (_tile_num > 1) {
    LOG_INF("[%s]4 ---ext1 is leftmost, 1st tile\n", __FUNCTION__);
    LOG_INF("[%s]4 ext1_l_eng_s_x=%d, ext1_r_eng_s_x=%d, ext1_occ_st_x=%d\n",
    __FUNCTION__, enqueData.mDpeConfig.Dpe_DVSSettings.ext1_eng_start_x_L,
    enqueData.mDpeConfig.Dpe_DVSSettings.ext1_eng_start_x_R,
    enqueData.mDpeConfig.Dpe_DVSSettings.ext1_occ_start_x);
    LOG_INF("[%s]4 ext1frm_w=%d, ext1eng_w=%d ext1occ_w=%d ext1_outadj_w=%d\n",
    __FUNCTION__, enqueData.mDpeConfig.Dpe_DVSSettings.ext1_frm_width,
    enqueData.mDpeConfig.Dpe_DVSSettings.ext1_eng_width,
    enqueData.mDpeConfig.Dpe_DVSSettings.ext1_occ_width,
    enqueData.mDpeConfig.Dpe_DVSSettings.ext1_out_adj_width);

    LOG_INF("[%s]4 ---ext2 is righmost, last tile\n", __FUNCTION__);
    LOG_INF("[%s]4 ext2_l_eng_s_x=%d, ext2_r_eng_s_x=%d, ext2_occst_x=%d\n",
    __FUNCTION__, enqueData.mDpeConfig.Dpe_DVSSettings.ext2_eng_start_x_L,
    enqueData.mDpeConfig.Dpe_DVSSettings.ext2_eng_start_x_R,
    enqueData.mDpeConfig.Dpe_DVSSettings.ext2_occ_start_x);
    LOG_INF("[%s]4 ext2frm_w=%d, ext2eng_w=%d, ext2occ_w=%d,ext2outadjw=%d\n",
    __FUNCTION__, enqueData.mDpeConfig.Dpe_DVSSettings.ext2_frm_width,
    enqueData.mDpeConfig.Dpe_DVSSettings.ext2_eng_width,
    enqueData.mDpeConfig.Dpe_DVSSettings.ext2_occ_width,
    enqueData.mDpeConfig.Dpe_DVSSettings.ext2_out_adj_width);
  }
}

bool R2TileUpdate(DPEParamV4L2& enqueData) {
  int Tile_update = MFALSE;
  int g_dvs_alignment = 32;
  int g_hw_tile_occ_width_limit = 544;
  int g_dvp_input_is_big = 1;
  int result = 0;

  const int pitch_output = \
  (enqueData.mDpeConfig.Dpe_DVSSettings.frm_width - (2 * \
  enqueData.mDpeConfig.Dpe_DVSSettings.l_eng_start_x));  //  ext1_eng_start_x_L


  LOG_INF(" 1 default output_pitch:%d ,l_eng_start_x =%d,_pitch:%d(%d)\n",
  pitch_output,
  enqueData.mDpeConfig.Dpe_DVSSettings.l_eng_start_x,
  enqueData.mDpeConfig.Dpe_DVSSettings.dram_pxl_pitch);

  // check alignment
  if (enqueData.mDpeConfig.Dpe_DVSSettings.ext_frm_mode_en == 1 && \
    pitch_output % g_dvs_alignment != 0) {
    LOG_INF("[%s]2 pitch_output=%d should be %d-aligned\n",
    __FUNCTION__, pitch_output, g_dvs_alignment);
  }

  // check what we have to update
  bool need_update_tile_size = false;
  bool need_update_tile_num = false;

  // 0. check original tile num to limit
  int max_pitch_of_ori_tile_num =
  enqueData.mDpeConfig.Dpe_DVSSettings.ext_frm_num * \
  g_hw_tile_occ_width_limit;
  LOG_INF("[%s]3 max_pitch_of_ori_tile_num =%d\n", __FUNCTION__,
  max_pitch_of_ori_tile_num);
  if (max_pitch_of_ori_tile_num > 0 &&
    max_pitch_of_ori_tile_num >= pitch_output) {
    LOG_INF("[%s] 4 original tile num = %d valid\n", __FUNCTION__,
    enqueData.mDpeConfig.Dpe_DVSSettings.ext_frm_num);

    // check original tile width sum to pitch_output
    LOG_INF("[%s]5 occ_width =%d , ext_frm_num=%d ,ext2_occ_width =%d\n",
    __FUNCTION__, enqueData.mDpeConfig.Dpe_DVSSettings.occ_width,
    enqueData.mDpeConfig.Dpe_DVSSettings.ext_frm_num,
    enqueData.mDpeConfig.Dpe_DVSSettings.ext2_occ_width);
    int tile_occ_width_sum = \
    enqueData.mDpeConfig.Dpe_DVSSettings.occ_width * \
    (enqueData.mDpeConfig.Dpe_DVSSettings.ext_frm_num - 1) + \
    enqueData.mDpeConfig.Dpe_DVSSettings.ext2_occ_width;
    LOG_INF("[%s]6 tile_occ_width_sum =%d\n", __FUNCTION__,
    enqueData.mDpeConfig.Dpe_DVSSettings.occ_width,
    enqueData.mDpeConfig.Dpe_DVSSettings.ext_frm_num,
    enqueData.mDpeConfig.Dpe_DVSSettings.ext2_occ_width);
    if (tile_occ_width_sum == pitch_output) {
      LOG_INF("[%s] 7original tile width sum=%d == pitch_output=%d, valid!\n",
      __FUNCTION__, tile_occ_width_sum, pitch_output);
    } else {
      LOG_INF("[%s] 8 tile width sum=%d != pitch_output=%d, invalid...\n",
      __FUNCTION__, tile_occ_width_sum, pitch_output);
      need_update_tile_size = true;
    }
  } else {
    LOG_INF("[%s]9 original tile num = %d invalid\n",
    __FUNCTION__, enqueData.mDpeConfig.Dpe_DVSSettings.ext_frm_num);
    need_update_tile_num = true;
    need_update_tile_size = true;
  }

  // 1. update tile num
  if (need_update_tile_num) {
    LOG_INF("[%s] 10 auto update tile num...pitch_output %d \n",
    __FUNCTION__, pitch_output);

    int auto_tile_num = 0;
    for (auto_tile_num = 1; auto_tile_num < 8; auto_tile_num++) {
      int per_occ_width = pitch_output / auto_tile_num;

      LOG_INF("[%s]11 per_occ_width =%d \n", __FUNCTION__, per_occ_width);
      if (per_occ_width <= g_hw_tile_occ_width_limit) {
        break;
      }
    }
    enqueData.mDpeConfig.Dpe_DVSSettings.ext_frm_num = auto_tile_num;
    LOG_INF("[%s] 12 best tile num=%d\n", __FUNCTION__,
    enqueData.mDpeConfig.Dpe_DVSSettings.ext_frm_num);
  }

  // 1.5 auto turn off tile if tile num=1
  if (enqueData.mDpeConfig.Dpe_DVSSettings.ext_frm_num == 1) {
    LOG_INF("[%s] 13 turn off tile mode becasue ext_frm_num=%d\n",
    __FUNCTION__, enqueData.mDpeConfig.Dpe_DVSSettings.ext_frm_num);
    enqueData.mDpeConfig.Dpe_DVSSettings.ext_frm_mode_en = 0;
  }

  // 2. update tile size
  if (need_update_tile_size) {
    LOG_INF("[%s] 14 auto update tile size...\n", __FUNCTION__);

    LOG_INF("[%s]15 pitch_output=%d ext_frm_num=%d g_dvs_alignment=%d\n",
    __FUNCTION__, pitch_output,
    enqueData.mDpeConfig.Dpe_DVSSettings.ext_frm_num,
    g_dvs_alignment);


    int best_occ_width = \
    static_cast<int>(std::ceil((static_cast<float>(pitch_output)
    / static_cast<float> (enqueData.mDpeConfig.Dpe_DVSSettings.ext_frm_num))
    / static_cast<float> (g_dvs_alignment)) * g_dvs_alignment);

    //  (int)std::ceil(((float)pitch_output
    //   / (float)enqueData.mDpeConfig.Dpe_DVSSettings.ext_frm_num)
    //   / (float)g_dvs_alignment) * g_dvs_alignment;

    LOG_INF("[%s]16 best_occ_width=%d\n", __FUNCTION__, best_occ_width);
    LOG_INF("[%s]17 l_eng_start_x=%d r_eng_start_x=%d\n", __FUNCTION__,
    enqueData.mDpeConfig.Dpe_DVSSettings.l_eng_start_x,
    enqueData.mDpeConfig.Dpe_DVSSettings.r_eng_start_x);
    int best_eng_width = best_occ_width + \
    (enqueData.mDpeConfig.Dpe_DVSSettings.l_eng_start_x - \
    enqueData.mDpeConfig.Dpe_DVSSettings.r_eng_start_x);

    LOG_INF("[%s]18 best_eng_width=%d\n", __FUNCTION__, best_eng_width);
    int best_frm_width = \
    best_eng_width + \
    (enqueData.mDpeConfig.Dpe_DVSSettings.l_eng_start_x - \
    enqueData.mDpeConfig.Dpe_DVSSettings.r_eng_start_x);
    LOG_INF("[%s]19 best_frm_width=%d\n", __FUNCTION__, best_frm_width);
    enqueData.mDpeConfig.Dpe_DVSSettings.frm_width = best_frm_width;
    enqueData.mDpeConfig.Dpe_DVSSettings.eng_width = best_eng_width;
    enqueData.mDpeConfig.Dpe_DVSSettings.occ_width = best_occ_width;
    LOG_INF("[%s]20 best frm_width=%d eng_width=%d occ_width=%d\n",
    __FUNCTION__, enqueData.mDpeConfig.Dpe_DVSSettings.frm_width,
    enqueData.mDpeConfig.Dpe_DVSSettings.eng_width,
    enqueData.mDpeConfig.Dpe_DVSSettings.occ_width);
  }

  // start_x constraint on tile mode: ext1_start_x == 0 or start_x
  if (enqueData.mDpeConfig.Dpe_DVSSettings.ext_frm_mode_en == 1) {
    if (enqueData.mDpeConfig.Dpe_DVSSettings.ext1_eng_start_x_L != 0 &&
      enqueData.mDpeConfig.Dpe_DVSSettings.ext1_eng_start_x_L != \
      enqueData.mDpeConfig.Dpe_DVSSettings.l_eng_start_x) {
      LOG_INF("[%s] 21 make l_eng_start_x = ext1_l_eng_start_x\n",
      __FUNCTION__);
      enqueData.mDpeConfig.Dpe_DVSSettings.l_eng_start_x = \
      enqueData.mDpeConfig.Dpe_DVSSettings.ext1_eng_start_x_L;
    }
  }

  //  update DVS
  //  R2DVSUpdateSize (enqueData);
  R2DVSUpdateSize(enqueData,
  enqueData.mDpeConfig.Dpe_DVSSettings.frm_width,
  enqueData.mDpeConfig.Dpe_DVSSettings.frm_height,
  enqueData.mDpeConfig.Dpe_DVSSettings.l_eng_start_x,
  enqueData.mDpeConfig.Dpe_DVSSettings.r_eng_start_x,
  enqueData.mDpeConfig.Dpe_DVSSettings.eng_start_y,
  enqueData.mDpeConfig.Dpe_DVSSettings.ext1_eng_start_x_L,
  enqueData.mDpeConfig.Dpe_DVSSettings.ext1_eng_start_x_R,
  enqueData.mDpeConfig.Dpe_DVSSettings.ext_frm_num,
  enqueData.mDpeConfig.Dpe_DVSSettings.dram_pxl_pitch);

  LOG_INF("1 update DVS ext_frm_mode_en = %d ,ext_frm_num = %d \n",
  enqueData.mDpeConfig.Dpe_DVSSettings.ext_frm_mode_en,
  enqueData.mDpeConfig.Dpe_DVSSettings.ext_frm_num);
  LOG_INF("1ext1_eng_start_x_L = %d ,ext1_eng_start_x_R = %d\n",
  enqueData.mDpeConfig.Dpe_DVSSettings.ext1_eng_start_x_L,
  enqueData.mDpeConfig.Dpe_DVSSettings.ext1_eng_start_x_R);
  LOG_INF("ext1_occ_start_x = %d ,ext1_occ_width = %d\n",
  enqueData.mDpeConfig.Dpe_DVSSettings.ext1_occ_start_x,
  enqueData.mDpeConfig.Dpe_DVSSettings.ext1_occ_width);
  LOG_INF("ext1_out_adj_w= %d ,ext1_frm_width= %d,ext1_eng_width = %d\n",
  enqueData.mDpeConfig.Dpe_DVSSettings.ext1_out_adj_width,
  enqueData.mDpeConfig.Dpe_DVSSettings.ext1_frm_width,
  enqueData.mDpeConfig.Dpe_DVSSettings.ext1_eng_width);

  LOG_INF("[%s]2 update DVS ext2_eng_start_x_ = %d,ext2_eng_start_x_R= %d\n",
  __FUNCTION__,
  enqueData.mDpeConfig.Dpe_DVSSettings.ext2_eng_start_x_L,
  enqueData.mDpeConfig.Dpe_DVSSettings.ext2_eng_start_x_R);
  LOG_INF("ext2_occ_start_x = %d ,ext2_occ_width = %d\n",
  enqueData.mDpeConfig.Dpe_DVSSettings.ext2_occ_start_x,
  enqueData.mDpeConfig.Dpe_DVSSettings.ext2_occ_width);
  LOG_INF("ext2_out_adj_width = %d,ext2_frm_width= %d,ext2_eng_width=%d\n",
  enqueData.mDpeConfig.Dpe_DVSSettings.ext2_out_adj_width,
  enqueData.mDpeConfig.Dpe_DVSSettings.ext2_frm_width,
  enqueData.mDpeConfig.Dpe_DVSSettings.ext2_eng_width);

  // update pitch
//  int dvs_pad_x = \
//  (enqueData.mDpeConfig.Dpe_DVSSettings.ext_frm_mode_en == 1) ? \
//  enqueData.mDpeConfig.Dpe_DVSSettings.ext1_occ_start_x : \
//  enqueData.mDpeConfig.Dpe_DVSSettings.occ_start_x;

//  int dvp_width = \
//  (g_dvp_input_is_big == 1) ? \
//  enqueData.mDpeConfig.Dpe_DVSSettings.dram_pxl_pitch - \
//  (2 * dvs_pad_x) : \
//  enqueData.mDpeConfig.Dpe_DVSSettings.out_adj_width;

//  int dvp_height = \
//  (g_dvp_input_is_big == 1) ? \
//  enqueData.mDpeConfig.Dpe_DVSSettings.eng_height - \
//  (2 * enqueData.mDpeConfig.Dpe_DVSSettings.eng_start_y) \
//  : enqueData.mDpeConfig.Dpe_DVSSettings.out_adj_height;

  // update DVP

//  enqueData.mDpeConfig.Dpe_DVPSettings.frm_width = dvp_width;
//  enqueData.mDpeConfig.Dpe_DVPSettings.frm_height = dvp_height;
//  enqueData.mDpeConfig.Dpe_DVPSettings.eng_width =
//  enqueData.mDpeConfig.Dpe_DVPSettings.frm_width;
//  enqueData.mDpeConfig.Dpe_DVPSettings.eng_height =
//  enqueData.mDpeConfig.Dpe_DVPSettings.frm_height;
//  enqueData.mDpeConfig.Dpe_DVPSettings.eng_start_x = 0;
//  enqueData.mDpeConfig.Dpe_DVPSettings.eng_start_y = 0;
//  enqueData.mDpeConfig.Dpe_DVPSettings.occdv_width =
//  enqueData.mDpeConfig.Dpe_DVPSettings.frm_width;
//  enqueData.mDpeConfig.Dpe_DVPSettings.occdv_height =
//  enqueData.mDpeConfig.Dpe_DVPSettings.frm_height;
//  //_r2obj_dvp_ctrl.c_occdv_eng_start_x = 0;
//  //_r2obj_dvp_ctrl.c_occdv_eng_start_y = 0;
//  LOG_INF("[%s] DVP frm_width=%d frm_height=%d\n",
//  __FUNCTION__, enqueData.mDpeConfig.Dpe_DVPSettings.frm_width,
//  enqueData.mDpeConfig.Dpe_DVPSettings.frm_height);

//  // update DVGF
//  enqueData.mDpeConfig.Dpe_DVGFSettings.frm_width = dvp_width;
//  enqueData.mDpeConfig.Dpe_DVGFSettings.frm_height = dvp_height;
//  enqueData.mDpeConfig.Dpe_DVGFSettings.eng_width =
//  enqueData.mDpeConfig.Dpe_DVGFSettings.frm_width;
//  enqueData.mDpeConfig.Dpe_DVGFSettings.eng_height =
//  enqueData.mDpeConfig.Dpe_DVGFSettings.frm_height;
//  enqueData.mDpeConfig.Dpe_DVGFSettings.eng_start_x = 0;
//  enqueData.mDpeConfig.Dpe_DVGFSettings.eng_start_y = 0;
//  LOG_INF("[%s] DVGF frm_width=%d frm_height=%d\n", __FUNCTION__,
//  enqueData.mDpeConfig.Dpe_DVGFSettings.frm_width,
//  enqueData.mDpeConfig.Dpe_DVGFSettings.frm_height);
  result =
  (enqueData.mDpeConfig.Dpe_DVSSettings.ext_frm_mode_en == 1) ? true : false;
  return result;
}
void GetDVP_FD(DPEParamV4L2& enqueData) {
    Imem_Buffer_Dvp_Y.virtAddr = reinterpret_cast<void*> \
    (enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_Y->getBufVA(0));
    enqueData.mDpeConfig.Dpe_InBuf_SrcImg_Y =
    (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Dvp_Y.virtAddr);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_fd =
    enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_Y->getPlaneFD(0);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_Ofs =
    enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_Y->getPlaneOffsetInBytes(0);
    if (g_DPEumpEnable == 1) {
      LOG_INF("Imem_Buffer_Dvp_Y, FD: %d ,ofset = %d\n",
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_fd,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_Ofs);
    }
    //  ------------------------------------------DVP_pxInDram_C
    Imem_Buffer_Dvp_C.virtAddr = reinterpret_cast<void*> \
    (enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_C->getBufVA(1));
    enqueData.mDpeConfig.Dpe_InBuf_SrcImg_C =
    (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Dvp_C.virtAddr);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_C_fd =
    enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_C->getPlaneFD(1);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_C_Ofs =
    enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_C->getPlaneOffsetInBytes(1);
    if (g_DPEumpEnable == 1) {
      LOG_INF("Imem_Buffer_Dvp_C , FD: %d ,ofset = %d\n",
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_C_fd,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_C_Ofs);
    }
    //  ------------------------------------------DVP_pxInDram_occ
    Imem_Buffer_In_OCC.virtAddr = reinterpret_cast<void*> \
    (enqueData.ConfigBuffer.Dpe_InBuf_OCC->getBufVA(0));
    enqueData.mDpeConfig.Dpe_InBuf_OCC =
    (intptr_t)reinterpret_cast<void*>(Imem_Buffer_In_OCC.virtAddr);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_OCC_fd =
    enqueData.ConfigBuffer.Dpe_InBuf_OCC->getPlaneFD(0);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_OCC_Ofs =
    enqueData.ConfigBuffer.Dpe_InBuf_OCC->getPlaneOffsetInBytes(0);
    if (g_DPEumpEnable == 1) {
      LOG_INF("Imem_Buffer_Out_OCC, FD: %d ,ofset = %d\n",
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_OCC_fd,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_OCC_Ofs);
    }
    //  ------------------------------------------DVP_crmInDram
    Imem_Buffer_Out_CRM.virtAddr = reinterpret_cast<void*> \
    (enqueData.ConfigBuffer.Dpe_OutBuf_CRM->getBufVA(0));
    enqueData.mDpeConfig.Dpe_OutBuf_CRM =
    (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Out_CRM.virtAddr);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_CRM_fd =
    enqueData.ConfigBuffer.Dpe_OutBuf_CRM->getPlaneFD(0);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_CRM_Ofs =
    enqueData.ConfigBuffer.Dpe_OutBuf_CRM->getPlaneOffsetInBytes(0);
    if (g_DPEumpEnable == 1) {
      LOG_INF("Imem_Buffer_Out_CRM , FD: %d\n",
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_CRM_fd);
      //  enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_CRM_Ofs);
    }
    /*Imem_Buffer_Out_ASF_RM.virtAddr = reinterpret_cast<void*> \
    (enqueData.ConfigBuffer.Dpe_OutBuf_ASF_RM->getBufVA(0));
     enqueData.mDpeConfig.Dpe_OutBuf_ASF_RM =
     (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Out_ASF_RM.virtAddr);
     enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_RM_fd =
     enqueData.ConfigBuffer.Dpe_OutBuf_ASF_RM->getPlaneFD(0);
     enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_RM_Ofs =
     enqueData.ConfigBuffer.Dpe_OutBuf_ASF_RM->getPlaneOffsetInBytes(0);
     if (g_DPEumpEnable == 1) {
       LOG_INF("Imem_Buffer_Out_ASF_RM , FD: %d\n",
       enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_RM_fd);
       //  enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_RM_Ofs);
     }*/
    //  ------------------------------------------DVP_WMH_rd_outDram
    if (enqueData.mDpeConfig.Dpe_is16BitMode == 0) {
      Imem_Buffer_Out_WMF_RD.virtAddr = reinterpret_cast<void*> \
      (enqueData.ConfigBuffer.Dpe_OutBuf_WMF_RD->getBufVA(0));
      enqueData.mDpeConfig.Dpe_OutBuf_WMF_RD =
      (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Out_WMF_RD.virtAddr);
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_WMF_RD_fd =
      enqueData.ConfigBuffer.Dpe_OutBuf_WMF_RD->getPlaneFD(0);
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_WMF_RD_Ofs =
      enqueData.ConfigBuffer.Dpe_OutBuf_WMF_RD->getPlaneOffsetInBytes(0);
      if (g_DPEumpEnable == 1) {
        LOG_INF("Imem_Buffer_Out_WMF_RD, FD: %d\n",
        enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_WMF_RD_fd);
        //  enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_WMF_RD_Ofs);
      }
    } else {
      //  -----------for 16bit-------------------------------DVP_asf_rd_outDram
      Imem_Buffer_Out_ASF_RD.virtAddr = reinterpret_cast<void*> \
      (enqueData.ConfigBuffer.Dpe_OutBuf_ASF_RD->getBufVA(0));
      enqueData.mDpeConfig.Dpe_OutBuf_ASF_RD =
      (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Out_ASF_RD.virtAddr);
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_RD_fd =
      enqueData.ConfigBuffer.Dpe_OutBuf_ASF_RD->getPlaneFD(0);
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_RD_Ofs =
      enqueData.ConfigBuffer.Dpe_OutBuf_ASF_RD->getPlaneOffsetInBytes(0);
      if (g_DPEumpEnable == 1) {
        LOG_INF("Imem_Buffer_Out_ASF_RD , FD: %d\n",
        enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_RD_fd);
        //  enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_RD_Ofs);
      }
    Imem_Buffer_In_OCC_EXT.virtAddr = reinterpret_cast<void*> \
    (enqueData.ConfigBuffer.Dpe_InBuf_OCC_Ext->getBufVA(0));
    enqueData.mDpeConfig.Dpe_InBuf_OCC_Ext =
    (intptr_t)reinterpret_cast<void*>(Imem_Buffer_In_OCC_EXT.virtAddr);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_OCC_Ext_fd =
    enqueData.ConfigBuffer.Dpe_InBuf_OCC_Ext->getPlaneFD(0);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_OCC_Ext_Ofs =
    enqueData.ConfigBuffer.Dpe_InBuf_OCC_Ext->getPlaneOffsetInBytes(0);
    if (g_DPEumpEnable == 1) {
      LOG_INF("Imem_Buffer_In_OCC_EXT , FD: %d\n",
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_OCC_Ext_fd);
      //  enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_OCC_Ext_Ofs);
    }
    /*Imem_Buffer_Out_ASF_RM_EXT.virtAddr = reinterpret_cast<void*> \
    (enqueData.ConfigBuffer.Dpe_OutBuf_ASF_RM_Ext->getBufVA(0));
    enqueData.mDpeConfig.Dpe_OutBuf_ASF_RM_Ext =
    (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Out_ASF_RM_EXT.virtAddr);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_RM_Ext_fd =
    enqueData.ConfigBuffer.Dpe_OutBuf_ASF_RM_Ext->getPlaneFD(0);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_RM_Ext_Ofs =
    enqueData.ConfigBuffer.Dpe_OutBuf_ASF_RM_Ext->getPlaneOffsetInBytes(0);
    if (g_DPEumpEnable == 1) {
      LOG_INF("Imem_Buffer_Out_ASF_RM_EXT , FD: %d\n",
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_RM_Ext_fd);
      //  enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_RM_Ext_Ofs);
    }*/
      Imem_Buffer_Out_ASF_RD_EXT.virtAddr = reinterpret_cast<void*> \
      (enqueData.ConfigBuffer.Dpe_OutBuf_ASF_RD_Ext->getBufVA(0));
      enqueData.mDpeConfig.Dpe_OutBuf_ASF_RD_Ext =
      (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Out_ASF_RD_EXT.virtAddr);
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_RD_Ext_fd =
      enqueData.ConfigBuffer.Dpe_OutBuf_ASF_RD_Ext->getPlaneFD(0);
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_RD_Ext_Ofs =
      enqueData.ConfigBuffer.Dpe_OutBuf_ASF_RD_Ext->getPlaneOffsetInBytes(0);
      if (g_DPEumpEnable == 1) {
        LOG_INF("Imem_Buffer_Out_ASF_RD_EXT , FD: %d\n",
        enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_RD_Ext_fd);
        //  enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_RD_Ext_Ofs);
      }
      Imem_Buffer_Out_ASF_HF_EXT.virtAddr = reinterpret_cast<void*> \
      (enqueData.ConfigBuffer.Dpe_OutBuf_ASF_HF_Ext->getBufVA(0));
      enqueData.mDpeConfig.Dpe_OutBuf_ASF_HF_Ext =
      (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Out_ASF_HF_EXT.virtAddr);
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_HF_Ext_fd =
      enqueData.ConfigBuffer.Dpe_OutBuf_ASF_HF_Ext->getPlaneFD(0);
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_HF_Ext_Ofs =
      enqueData.ConfigBuffer.Dpe_OutBuf_ASF_HF_Ext->getPlaneOffsetInBytes(0);
      if (g_DPEumpEnable == 1) {
        LOG_INF("Imem_Buffer_Out_ASF_HF_EXT , FD: %d\n",
        enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_HF_Ext_fd);
        //  enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_HF_Ext_Ofs);
      }
    }
    Imem_Buffer_Out_ASF_HF.virtAddr = reinterpret_cast<void*> \
    (enqueData.ConfigBuffer.Dpe_OutBuf_ASF_HF->getBufVA(0));
    enqueData.mDpeConfig.Dpe_OutBuf_ASF_HF =
    (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Out_ASF_HF.virtAddr);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_HF_fd =
    enqueData.ConfigBuffer.Dpe_OutBuf_ASF_HF->getPlaneFD(0);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_HF_Ofs =
    enqueData.ConfigBuffer.Dpe_OutBuf_ASF_HF->getPlaneOffsetInBytes(0);
    if (g_DPEumpEnable == 1) {
      LOG_INF("Imem_Buffer_Out_ASF_HF , FD: %d, Ofs: %d\n",
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_HF_fd);
      //  enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_HF_Ofs);
    }
    if (enqueData.mDpeConfig.Dpe_is16BitMode == 0) {
      Imem_Buffer_Out_WMF_FILT.virtAddr = reinterpret_cast<void*> \
      (enqueData.ConfigBuffer.Dpe_OutBuf_WMF_FILT->getBufVA(0));
      enqueData.mDpeConfig.Dpe_OutBuf_WMF_FILT =
      (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Out_WMF_FILT.virtAddr);
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_WMF_FILT_fd =
      enqueData.ConfigBuffer.Dpe_OutBuf_WMF_FILT->getPlaneFD(0);
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_WMF_FILT_Ofs =
      enqueData.ConfigBuffer.Dpe_OutBuf_WMF_FILT->getPlaneOffsetInBytes(0);
      if (g_DPEumpEnable == 1) {
        LOG_INF("Imem_Buffer_Out_WMF_FILT, FD: %d\n",
        enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_WMF_FILT_fd);
        //  enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_WMF_FILT_Ofs);
      }
    }
}
void GetDVGF_FD(DPEParamV4L2& enqueData) {
    Imem_Buffer_Dvp_Y.virtAddr = reinterpret_cast<void*> \
    (enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_Y->getBufVA(0));

    enqueData.mDpeConfig.Dpe_InBuf_SrcImg_Y = \
    (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Dvp_Y.virtAddr);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_fd = \
    enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_Y->getPlaneFD(0);

    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_Ofs = \
    enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_Y->getPlaneOffsetInBytes(0);
    if (g_DPEumpEnable == 1) {
      LOG_INF("Imem_Buffer_DVGF_Y , FD: %d ,ofset = %d\n",
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_fd,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_Ofs);
    }
    Imem_Buffer_Dvp_C.virtAddr = reinterpret_cast<void*> \
    (enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_C->getBufVA(1));
    enqueData.mDpeConfig.Dpe_InBuf_SrcImg_C =
    (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Dvp_C.virtAddr);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_C_fd =
    enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_C->getPlaneFD(1);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_C_Ofs =
    enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_C->getPlaneOffsetInBytes(1);
    if (g_DPEumpEnable == 1) {
      LOG_INF("Imem_Buffer_DVGF_C , FD: %d ,ofset = %d\n",
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_C_fd,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_C_Ofs);
    }

    Imem_Buffer_Dvp_C_Pre.virtAddr = reinterpret_cast<void*> \
    (enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_C_Pre->getBufVA(1));
    enqueData.mDpeConfig.Dpe_InBuf_SrcImg_C_Pre =
    (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Dvp_C_Pre.virtAddr);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_C_Pre_fd =
    enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_C_Pre->getPlaneFD(1);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_C_Pre_Ofs =
    enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_C_Pre->getPlaneOffsetInBytes(1);
    if (g_DPEumpEnable == 1) {
      LOG_INF("Imem_Buffer_DVGF_C_Pre FD: %d ,ofset = %d\n",
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_C_Pre_fd,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_C_Pre_Ofs);
    }
    Imem_Buffer_Dvp_Y_Pre.virtAddr = reinterpret_cast<void*> \
    (enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_Y_Pre->getBufVA(0));
    enqueData.mDpeConfig.Dpe_InBuf_SrcImg_Y_Pre =
    (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Dvp_Y_Pre.virtAddr);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_Pre_fd =
    enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_Y_Pre->getPlaneFD(0);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_Pre_Ofs =
    enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_Y_Pre->getPlaneOffsetInBytes(0);
    if (g_DPEumpEnable == 1) {
      LOG_INF("Imem_Buffer_DVGF_Y_Pre FD: %d ,ofset = %d\n",
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_Pre_fd,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_Pre_Ofs);
    }
    Imem_Buffer_Out_OCC_EXT.virtAddr = reinterpret_cast<void*> \
    (enqueData.ConfigBuffer.Dpe_OutBuf_OCC_Ext->getBufVA(0));
    enqueData.mDpeConfig.Dpe_OutBuf_OCC_Ext =
    (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Out_OCC_EXT.virtAddr);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_OCC_Ext_fd = \
    enqueData.ConfigBuffer.Dpe_OutBuf_OCC_Ext->getPlaneFD(0);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_OCC_Ext_Ofs = \
    enqueData.ConfigBuffer.Dpe_OutBuf_OCC_Ext->getPlaneOffsetInBytes(0);
    if (g_DPEumpEnable == 1) {
      LOG_INF("Imem_Buffer_Out_OCC_EXT  FD: %d\n",
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_OCC_Ext_fd);
      //  enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_OCC_Ext_Ofs);
    }
    Imem_Buffer_Out_WT_Fnl.virtAddr = reinterpret_cast<void*> \
    (enqueData.ConfigBuffer.Dpe_OutBuf_WT_Fnl->getBufVA(0));
    enqueData.mDpeConfig.Dpe_OutBuf_WT_Fnl =
    (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Out_WT_Fnl.virtAddr);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_WT_Fnl_fd =
    enqueData.ConfigBuffer.Dpe_OutBuf_WT_Fnl->getPlaneFD(0);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_WT_Fnl_Ofs =
    enqueData.ConfigBuffer.Dpe_OutBuf_WT_Fnl->getPlaneOffsetInBytes(0);
    if (g_DPEumpEnable == 1) {
      LOG_INF("Imem_Buffer_Out_WMF_FILT FD: %d\n",
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_WT_Fnl_fd);
      // enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_WT_Fnl_Ofs);
    }
    Imem_Buffer_Out_RW_IIR.virtAddr = reinterpret_cast<void*> \
    (enqueData.ConfigBuffer.Dpe_OutBuf_RW_IIR->getBufVA(0));
    enqueData.mDpeConfig.Dpe_OutBuf_RW_IIR =
    (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Out_RW_IIR.virtAddr);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_RW_IIR_fd =
    enqueData.ConfigBuffer.Dpe_OutBuf_RW_IIR->getPlaneFD(0);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_RW_IIR_Ofs =
    enqueData.ConfigBuffer.Dpe_OutBuf_RW_IIR->getPlaneOffsetInBytes(0);
    if (g_DPEumpEnable == 1) {
      LOG_INF("Imem_Buffer_Out_RW_IIR VA: %x , FD: %d\n",
      enqueData.mDpeConfig.Dpe_OutBuf_RW_IIR,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_RW_IIR_fd);
    }
    Imem_Buffer_Out_WMF_FILT.virtAddr = reinterpret_cast<void*> \
    (enqueData.ConfigBuffer.Dpe_OutBuf_WMF_FILT->getBufVA(0));
    enqueData.mDpeConfig.Dpe_OutBuf_WMF_FILT =
    (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Out_WMF_FILT.virtAddr);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_WMF_FILT_fd =
    enqueData.ConfigBuffer.Dpe_OutBuf_WMF_FILT->getPlaneFD(0);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_WMF_FILT_Ofs =
    enqueData.ConfigBuffer.Dpe_OutBuf_WMF_FILT->getPlaneOffsetInBytes(0);
    if (g_DPEumpEnable == 1) {
      LOG_INF("Imem_Buffer_Out_WMF_FILT FD: %d\n",
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_WMF_FILT_fd);
    }
}


MBOOL DPEV4L2Stream::EGNenque(DPEParamV4L2& enqueData) {
  unsigned int SrcImg_Y_Size, OCC_Size, CRM_Size;
  unsigned int Imem_Size_Src_L, Imem_Size_Src_R, Imem_Size_VMap_L;
  unsigned int Imem_Size_VMap_R, Imem_Size_Out_OCC, Imem_Size_Out_OCC_EXT;
  unsigned int Imem_Size_Dvp_Y, Imem_Size_Dvp_C, Imem_Size_Out_CRM;
  unsigned int Imem_Size_Out_ASF_RD, Imem_Size_Out_ASF_HF;
  unsigned int Imem_Size_Out_WMF_FILT;

  unsigned int eng_base_w = 572;
  unsigned int eng_base_h = 720;
  unsigned int occ_w = 360;
  unsigned int DVS_P4_EN = 0;
  MINT32 DVS_SubModule;
  MINT32 DVS_adj;
  MINT32 DVS_SubModule_Hist;
  MINT32 DVP_SubModule;
  MINT32 DVGF_SubModule;
  void *get_metadata;
  struct DPE_Request *_req;
  struct mtk_img_uapi_regmap_raw_dvs *DVS_Truning;
  struct mtk_img_uapi_regmap_raw_dvp *DVP_Truning;
  struct mtk_img_uapi_regmap_raw_dvgf *DVGF_Truning;


  int nddret = MFALSE;
  int Tile_update = MFALSE;
  // char a[512] = "test.reg";
  // unsigned int dmabuf_fd;
  // unsigned int buffer_size = 100;


  // LOG_INF("Check Whether Enqueue is Enable Here");
  // if (mDequeThread != NULL)
    // ::sem_wait(&mDequeThread->mEnque);

  NSCam::TuningUtils::INdd* ndd = NSCam::TuningUtils::INdd::getInstance();
  if (ndd && ndd->is_enable_ndd()) {
    nddret = IsNddDump(enqueData, ndd, enqueData.ctrl_meta.category,
                      enqueData.ctrl_meta.nddData);
    if (nddret) {
        LOG_INF("Star Ndd dump nddret:%d ,catregory(%d)",
            nddret, enqueData.ctrl_meta.category);

        enqueData.ctrl_meta.needDump = true;
        LOG_INF("NDDdump_En:%d ,nddret:%d, pCtrlMeta->common.nddfn(%s),"
                "catregory(%d)!!",
                enqueData.ctrl_meta.needDump, nddret, enqueData.ctrl_meta.nddfp,
                enqueData.ctrl_meta.category);
    }
  }
#ifdef Mate_buf_en
  //  !Get Truning Data
  //  if (g_DPEumpEnable == 1)
  LOG_INF("DPE enque +,request_FN=%d\n", enqueData.request_FN);

  if (enqueData.mDpeConfig.Dpe_engineSelect == 1) {  //  DVS
    mtk_img_uapi_meta_raw_stats_cfg* tuning =
    reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*> \
    (enqueData.ConfigBuffer.Dpe_Config_Meta->getBufVA(0));
    if (g_DPEumpEnable == 1)
      LOG_INF("Get DVS meta\n");

    get_metadata = &(tuning->prot.dvs_e1);
    DVS_Truning = (struct mtk_img_uapi_regmap_raw_dvs *) get_metadata;
    // TuningBuf_ME
    if (g_DPEumpEnable == 1) {
      LOG_INF("1 enq DVS_ME_00:0x%lx ,meta DVS_ME_00:0x%lx,RESERVED =:0x%lx\n",
      enqueData.mDpeConfig.Dpe_DVSSettings.TuningBuf_ME.DVS_ME_00,
      DVS_Truning->DVS_DVS_ME_00, DVS_Truning->DVS_DVS_CTRL_RESERVED);
    }
     if (g_DPEumpEnable == 1) {
       LOG_INF("2.1 enq DVS_OCC_PQ_0:0x%lx ,meta DVS_OCC_PQ_0:0x%lx\n",
       enqueData.mDpeConfig.Dpe_DVSSettings.TuningBuf_OCC.DVS_OCC_PQ_0,
       DVS_Truning->DVS_DVS_OCC_PQ_0);
     }
    memcpy(&(enqueData.mDpeConfig.Dpe_DVSSettings.TuningBuf_ME.DVS_ME_00), \
    &(DVS_Truning->DVS_DVS_ME_00), \
    160);

    memcpy(&(enqueData.mDpeConfig.Dpe_DVSSettings.TuningBuf_ME.DVS_DEBUG), \
    &(DVS_Truning->DVS_DVS_DEBUG), \
    92);
    if ((enqueData.mDpeConfig.Dpe_DVSSettings.TuningBuf_ME.DVS_ME_00 == 0) ||
     (g_DPEumpEnable == 1)) {
     LOG_INF("1.2 enq DVS_ME_00:0x%lx ,DVS_ME_59:0x%lx\n",
     enqueData.mDpeConfig.Dpe_DVSSettings.TuningBuf_ME.DVS_ME_00,
     enqueData.mDpeConfig.Dpe_DVSSettings.TuningBuf_ME.DVS_ME_59);
    }

    // TuningBuf_OCC
    memcpy(&(enqueData.mDpeConfig.Dpe_DVSSettings.TuningBuf_OCC.DVS_OCC_PQ_0), \
    &(DVS_Truning->DVS_DVS_OCC_PQ_0), \
    24);

    memcpy(&(enqueData.mDpeConfig.Dpe_DVSSettings. \
    TuningBuf_OCC.DVS_OCC_PQ_10), \
    &(DVS_Truning->DVS_DVS_OCC_PQ_10), \
    16);

    memcpy(&(enqueData.mDpeConfig.Dpe_DVSSettings. \
    TuningBuf_OCC.DVS_OCC_HIST0), \
    &(DVS_Truning->DVS_DVS_OCC_HIST0), \
    76);
     if ((enqueData.mDpeConfig.Dpe_DVSSettings. \
      TuningBuf_OCC.DVS_OCC_PQ_0 == 0) || (g_DPEumpEnable == 1)) {
      LOG_INF("enq OCC_PQ_0:0x%lx ,OCC_PQ_12:0x%lx,meta OCC_PQ_0:0x%lx\n",
      enqueData.mDpeConfig.Dpe_DVSSettings.TuningBuf_OCC.DVS_OCC_PQ_0,
      enqueData.mDpeConfig.Dpe_DVSSettings.TuningBuf_OCC.DVS_OCC_PQ_12,
      DVS_Truning->DVS_DVS_OCC_PQ_0);
     }

    memcpy(&(enqueData.mDpeConfig.Dpe_DVSSettings.Tuning_meta_dvs.DVS_CTRL00), \
    &(DVS_Truning->DVS_DVS_CTRL00), \
    16);

    memcpy(&(enqueData.mDpeConfig.Dpe_DVSSettings.Tuning_meta_dvs.DVS_CTRL06), \
    &(DVS_Truning->DVS_DVS_CTRL06), \
    8);

    memcpy( \
    &(enqueData.mDpeConfig.Dpe_DVSSettings.Tuning_meta_dvs.DVS_SRC_CTRL), \
    &(DVS_Truning->DVS_DVS_SRC_CTRL), \
    32);

    DVS_SubModule =
    enqueData.mDpeConfig.Dpe_DVSSettings.Tuning_meta_dvs.DVS_CTRL00;

    memcpy(&(enqueData.mDpeConfig.Dpe_DVSSettings.Tuning_meta_dvs.DVS_SRC_00), \
    &(DVS_Truning->DVS_DVS_SRC_00), \
    160);

    DVS_SubModule_Hist =
    enqueData.mDpeConfig.Dpe_DVSSettings.Tuning_meta_dvs.DVS_SRC_00;

    DVS_adj = enqueData.mDpeConfig.Dpe_DVSSettings.Tuning_meta_dvs.DVS_SRC_28;
    if (g_DPEumpEnable == 1) {
      LOG_INF("enq DVS_CTRL00:0x%lx ,mCT00:0x%lx,Sub= 0x%lx,adj=0x%lx\n",
      enqueData.mDpeConfig.Dpe_DVSSettings.Tuning_meta_dvs.DVS_CTRL00,
      DVS_Truning->DVS_DVS_CTRL00, DVS_SubModule, DVS_adj);
    }

    enqueData.mDpeConfig.Dpe_DVSSettings.SubModule_EN.sbf_en =
    ((DVS_SubModule >> 12) & 0x01);
    enqueData.mDpeConfig.Dpe_DVSSettings.SubModule_EN.occ_en =
    ((DVS_SubModule >> 13) & 0x01);

    enqueData.mDpeConfig.Dpe_DVSSettings.SubModule_EN.occ_Hist_en =
    ((DVS_SubModule_Hist >> 10) & 0x01);

    if (((DVS_SubModule_Hist >> 1) & 0x01) == 0x01)
      enqueData.mDpeConfig.Dpe_DVSSettings.mainEyeSel = RIGHT;
    else
      enqueData.mDpeConfig.Dpe_DVSSettings.mainEyeSel = LEFT;

    enqueData.mDpeConfig.Dpe_is16BitMode =
    ((DVS_SubModule_Hist >> 0) & 0x01);

    enqueData.mDpeConfig.Dpe_DVSSettings.out_adj_dv_en =
    ((DVS_adj >> 23) & 0x01);
    enqueData.mDpeConfig.Dpe_DVSSettings.out_adj_en =
    ((DVS_adj >> 24) & 0x01);
    if (g_DPEumpEnable == 1) {
    LOG_INF("enq sbf_en:0x%lu ,occ_en:0x%lu, occ_Hist_en:0x%lu,DVS_adj:0x%lu\n",
      enqueData.mDpeConfig.Dpe_DVSSettings.SubModule_EN.sbf_en,
      enqueData.mDpeConfig.Dpe_DVSSettings.SubModule_EN.occ_en,
      enqueData.mDpeConfig.Dpe_DVSSettings.SubModule_EN.occ_Hist_en,
      enqueData.mDpeConfig.Dpe_DVSSettings.out_adj_dv_en);
    }
  } else if (enqueData.mDpeConfig.Dpe_engineSelect == 2) {  //  DVP
    mtk_img_uapi_meta_raw_stats_cfg* tuning = \
    reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*> \
    (enqueData.ConfigBuffer.Dpe_Config_Meta->getBufVA(0));
    if (g_DPEumpEnable == 1)
      LOG_INF("Get DVP meta\n");

    get_metadata = &(tuning->prot.dvp_e1);
    DVP_Truning = (struct mtk_img_uapi_regmap_raw_dvp *) get_metadata;
    if (g_DPEumpEnable == 1) {
     LOG_INF("3.1 enq DVP_CORE_00:0x%lx ,meta DVP_CORE_00:0x%lx\n",
     enqueData.mDpeConfig.Dpe_DVPSettings.TuningBuf_CORE.DVP_CORE_00,
     DVP_Truning->DVP_DVP_CORE_00);
    }
    memcpy(&(enqueData.mDpeConfig.Dpe_DVPSettings.TuningBuf_CORE.DVP_CORE_00), \
    &(DVP_Truning->DVP_DVP_CORE_00), \
    sizeof(enqueData.mDpeConfig.Dpe_DVPSettings.TuningBuf_CORE));
    if ((enqueData.mDpeConfig.Dpe_DVPSettings. \
      TuningBuf_CORE.DVP_CORE_00 == 0) ||
      (g_DPEumpEnable == 1)) {
      LOG_INF("3.2 enq DVP_CORE_00:0x%lx ,meta DVP_CORE_00:0x%lx\n",
      enqueData.mDpeConfig.Dpe_DVPSettings.TuningBuf_CORE.DVP_CORE_00,
      DVP_Truning->DVP_DVP_CORE_00);
    }
    memcpy(&(enqueData.mDpeConfig.Dpe_DVPSettings.Tuning_meta_dvp.DVP_CTRL04), \
    &(DVP_Truning->DVP_DVP_CTRL04), \
    sizeof(enqueData.mDpeConfig.Dpe_DVPSettings.Tuning_meta_dvp.DVP_CTRL04));

    DVP_SubModule =
    enqueData.mDpeConfig.Dpe_DVPSettings.Tuning_meta_dvp.DVP_CTRL04;
    if (g_DPEumpEnable == 1) {
      LOG_INF("3.3 enq DVP_CTRL04:0x%lx ,meta DVP_DVP_CTRL04:0x%lx\n",
      enqueData.mDpeConfig.Dpe_DVPSettings.Tuning_meta_dvp.DVP_CTRL04,
      DVP_Truning->DVP_DVP_CTRL04);
    }

    enqueData.mDpeConfig.Dpe_DVPSettings.SubModule_EN.asf_crm_en =
    (DVP_SubModule & 0x01);
    enqueData.mDpeConfig.Dpe_DVPSettings.SubModule_EN.asf_rm_en =
    ((DVP_SubModule >> 1) & 0x01);
    enqueData.mDpeConfig.Dpe_DVPSettings.SubModule_EN.asf_rd_en =
    ((DVP_SubModule >> 2) & 0x01);
    enqueData.mDpeConfig.Dpe_DVPSettings.SubModule_EN.asf_hf_en =
    ((DVP_SubModule >> 3) & 0x01);
    enqueData.mDpeConfig.Dpe_DVPSettings.SubModule_EN.wmf_rd_en =
    ((DVP_SubModule >> 4) & 0x01);
    enqueData.mDpeConfig.Dpe_DVPSettings.SubModule_EN.wmf_hf_en =
    ((DVP_SubModule >> 5) & 0x01);
    enqueData.mDpeConfig.Dpe_DVPSettings.SubModule_EN.wmf_filt_en =
    ((DVP_SubModule >> 6) & 0x01);
    enqueData.mDpeConfig.Dpe_DVPSettings.SubModule_EN.asf_hf_rounds =
    ((DVP_SubModule >> 8) & 0x0f);
    enqueData.mDpeConfig.Dpe_DVPSettings.SubModule_EN.asf_nb_rounds =
    ((DVP_SubModule >> 12) & 0x03);
    enqueData.mDpeConfig.Dpe_DVPSettings.SubModule_EN.wmf_filt_rounds =
    ((DVP_SubModule >> 16) & 0x03);
    enqueData.mDpeConfig.Dpe_DVPSettings.SubModule_EN.asf_recursive_en =
    ((DVP_SubModule >> 19) & 0x03);
    enqueData.mDpeConfig.Dpe_DVPSettings.SubModule_EN.asf_depth_mode =
    ((DVP_SubModule >> 22) & 0x01);

  } else if (enqueData.mDpeConfig.Dpe_engineSelect == 3) {
    mtk_img_uapi_meta_raw_stats_cfg* tuning = \
    reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*> \
    (enqueData.ConfigBuffer.Dpe_Config_Meta->getBufVA(0));
    if (g_DPEumpEnable == 1)
      LOG_INF("Get DVGF meta\n");

    get_metadata = &(tuning->prot.dvgf_e1);
    DVGF_Truning = (struct mtk_img_uapi_regmap_raw_dvgf *) get_metadata;

    if (g_DPEumpEnable == 1) {
     LOG_INF("4 First DVGF enq DVGF_CORE_00:0x%lx, DVGF_CORE_00:0x%lx\n",
     enqueData.mDpeConfig.Dpe_DVGFSettings.TuningBuf_CORE.DVGF_CORE_00,
     DVGF_Truning->DVGF_DVGF_CORE_00);
    }
    memcpy(
    &(enqueData.mDpeConfig.Dpe_DVGFSettings.TuningBuf_CORE.DVGF_CORE_00), \
    &(DVGF_Truning->DVGF_DVGF_CORE_00), \
    16);

    memcpy(
    &(enqueData.mDpeConfig.Dpe_DVGFSettings.TuningBuf_CORE.DVGF_CORE_05), \
    &(DVGF_Truning->DVGF_DVGF_CORE_05), \
    44);
    if ((enqueData.mDpeConfig.Dpe_DVGFSettings. \
      TuningBuf_CORE.DVGF_CORE_05 == 0) ||
      (g_DPEumpEnable == 1)) {
      LOG_INF("5 DVGF enq DVGF_CORE_05:0x%lx ,meta DVGF_CORE_05:0x%lx\n",
      enqueData.mDpeConfig.Dpe_DVGFSettings.TuningBuf_CORE.DVGF_CORE_05,
      DVGF_Truning->DVGF_DVGF_CORE_05);


      LOG_INF("4.1 First DVGF enq DVGF_CORE_00:0x%lx ,DVGF_CORE_00:0x%lx\n",
      enqueData.mDpeConfig.Dpe_DVGFSettings.TuningBuf_CORE.DVGF_CORE_00,
      DVGF_Truning->DVGF_DVGF_CORE_00);
    }
    memcpy(&(enqueData.mDpeConfig.Dpe_DVGFSettings. \
    TuningBuf_CORE.DVGF_CTRL_00), \
    &(DVGF_Truning->DVGF_DVGF_CTRL00), \
    16);

    memcpy(&(enqueData.mDpeConfig.Dpe_DVGFSettings. \
    TuningBuf_CORE.DVGF_CTRL_05), \
    &(DVGF_Truning->DVGF_DVGF_CTRL05), \
    4);

    memcpy(&(enqueData.mDpeConfig.Dpe_DVGFSettings.\
    TuningBuf_CORE.DVGF_CTRL_07), \
    &(DVGF_Truning->DVGF_DVGF_CTRL07), \
    12);

    memcpy(&(enqueData.mDpeConfig.Dpe_DVGFSettings. \
    TuningBuf_CORE.DVGF_DRAM_PITCH), \
    &(DVGF_Truning->DVGF_DVGF_DRAM_PITCH), \
    12);

    memcpy(&(enqueData.mDpeConfig.Dpe_DVGFSettings. \
    TuningBuf_CORE.DVGF_CTRL_RESERVED), \
    &(DVGF_Truning->DVGF_DVGF_CTRL_RESERVED), \
    8);
    if (( enqueData.mDpeConfig.Dpe_DVGFSettings. \
      TuningBuf_CORE.DVGF_CORE_00 == 0) ||
      (g_DPEumpEnable == 1)) {
      LOG_INF("4.2 DVGF enq DVGF_CORE_00:0x%lx ,CORE_00:0x%lx,CTRL00:0x%lx\n",
      enqueData.mDpeConfig.Dpe_DVGFSettings.TuningBuf_CORE.DVGF_CORE_00,
      DVGF_Truning->DVGF_DVGF_CORE_00, DVGF_Truning->DVGF_DVGF_CTRL00);
    }
    enqueData.mDpeConfig.Dpe_DVGFSettings.SubModule_EN.dpe_dvgf_en = 1;
  }
#endif
LOG_INF("MateCheck DVS_ME00:0x%lx ,DVP_00x%lx, DVGF00:0x%lx,occen:0x%lu\n",
   enqueData.mDpeConfig.Dpe_DVSSettings.TuningBuf_ME.DVS_ME_00,
   enqueData.mDpeConfig.Dpe_DVPSettings.TuningBuf_CORE.DVP_CORE_00,
   enqueData.mDpeConfig.Dpe_DVGFSettings.TuningBuf_CORE.DVGF_CORE_00,
   enqueData.mDpeConfig.Dpe_DVSSettings.SubModule_EN.occ_en);

  if (g_DPEumpEnable == 1) {
    LOG_INF("enqueData.mDpeConfig.Dpe_engineSelect = %d\n",
    enqueData.mDpeConfig.Dpe_engineSelect);
  }
  if ((enqueData.mDpeConfig.Dpe_engineSelect == 1) ||
      (enqueData.mDpeConfig.Dpe_engineSelect == 0)) {
    DVS_P4_EN = \
    (((enqueData.mDpeConfig.Dpe_DVSSettings.TuningBuf_ME.DVS_ME_28) \
    & 0x400) >> 10);
    if (g_DPEumpEnable == 1) {
      LOG_INF("frmWidth(%d),frm_height(%d)\n",
      enqueData.mDpeConfig.Dpe_DVSSettings.frm_width,
      enqueData.mDpeConfig.Dpe_DVSSettings.frm_height);
    }
    //  ----------------------------------------dpe_pxInDram_l_000
    Imem_Buffer_Src_L.virtAddr = reinterpret_cast<void*> \
    (enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_Y_L->getBufVA(0));
    enqueData.mDpeConfig.Dpe_InBuf_SrcImg_Y_L =
    (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Src_L.virtAddr);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_L_fd = \
    enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_Y_L->getPlaneFD(0);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_L_Ofs = \
    enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_Y_L->getPlaneOffsetInBytes(0);
    if (g_DPEumpEnable == 1) {
      LOG_INF("Imem_Buffer_Src_L , FD: %d\n",
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_L_fd);
      //  enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_L_Ofs);
    }
    //  -----------------------------------------dpe_pxInDram_r_000
    Imem_Buffer_Src_R.virtAddr = reinterpret_cast<void*> \
    (enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_Y_R->getBufVA(0));
    enqueData.mDpeConfig.Dpe_InBuf_SrcImg_Y_R =
    (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Src_R.virtAddr);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_R_fd = \
    enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_Y_R->getPlaneFD(0);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_R_Ofs = \
    enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_Y_R->getPlaneOffsetInBytes(0);
    if (g_DPEumpEnable == 1) {
      LOG_INF("Imem_Buffer_Src_R , FD: %d \n",
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_R_fd);
      //  enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_R_Ofs);
    }
    //  --------------------------------------dpe_occInDram_000
    Imem_Buffer_Out_OCC.virtAddr = reinterpret_cast<void*> \
    (enqueData.ConfigBuffer.Dpe_OutBuf_OCC->getBufVA(0));
    enqueData.mDpeConfig.Dpe_OutBuf_OCC =
    (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Out_OCC.virtAddr);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_OCC_fd = \
    enqueData.ConfigBuffer.Dpe_OutBuf_OCC->getPlaneFD(0);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_OCC_Ofs = \
    enqueData.ConfigBuffer.Dpe_OutBuf_OCC->getPlaneOffsetInBytes(0);
    if (g_DPEumpEnable == 1) {
      LOG_INF("Imem_Buffer_Out_OCC , FD: %d \n",
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_OCC_fd);
      //  enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_OCC_Ofs);
    }
    //  --------------------------------------dpe_occextInDram_000
      Imem_Buffer_Out_OCC_EXT.virtAddr = reinterpret_cast<void*> \
      (enqueData.ConfigBuffer.Dpe_OutBuf_OCC_Ext->getBufVA(0));
      enqueData.mDpeConfig.Dpe_OutBuf_OCC_Ext =
      (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Out_OCC_EXT.virtAddr);
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_OCC_Ext_fd = \
      enqueData.ConfigBuffer.Dpe_OutBuf_OCC_Ext->getPlaneFD(0);
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_OCC_Ext_Ofs = \
      enqueData.ConfigBuffer.Dpe_OutBuf_OCC_Ext->getPlaneOffsetInBytes(0);
      if (g_DPEumpEnable == 1) {
        LOG_INF("Imem_Buffer_Out_OCC_EXT , FD: %d,\n",
        enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_OCC_Ext_fd);
        //  enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_OCC_Ext_Ofs);
      }
      if (g_DPEumpEnable == 1) {
        LOG_INF("DVS_ME_28 VA: 0x%lx \n",
        enqueData.mDpeConfig.Dpe_DVSSettings.TuningBuf_ME.DVS_ME_28);
      }
    //  OCC_Hist////////////////////////////////
    Imem_Buffer_Out_OCC_HIST.virtAddr = reinterpret_cast<void*> \
    (enqueData.ConfigBuffer.Dpe_OutBuf_OCC_Hist->getBufVA(0));
    enqueData.mDpeConfig.Dpe_OutBuf_OCC_Hist =
    (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Out_OCC_HIST.virtAddr);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_Output_OCC_Hist_fd = \
    enqueData.ConfigBuffer.Dpe_OutBuf_OCC_Hist->getPlaneFD(0);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_Output_OCC_Hist_Ofs = \
    enqueData.ConfigBuffer.Dpe_OutBuf_OCC_Hist->getPlaneOffsetInBytes(0);
    if (g_DPEumpEnable == 1) {
      LOG_INF("Imem_Buffer_Out_OCC_Hist, FD: %d \n",
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_Output_OCC_Hist_fd);
      //  enqueData.mDpeConfig.DPE_DMapSettings.Dpe_Output_OCC_Hist_Ofs);
    }
    if (DVS_P4_EN == 1) {
      if (g_DPEumpEnable == 1)
        LOG_INF("P4 Enable \n");

      //  ---------------------------------------Dpe_InBuf_SrcImg_Y_L_Pre
      Imem_Buffer_P4_Src_L_Pre.virtAddr = reinterpret_cast<void*> \
      (enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_Y_L_Pre->getBufVA(0));
      enqueData.mDpeConfig.Dpe_InBuf_SrcImg_Y_L_Pre =
      (intptr_t)reinterpret_cast<void*>(Imem_Buffer_P4_Src_L_Pre.virtAddr);
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_L_Pre_fd = \
      enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_Y_L_Pre->getPlaneFD(0);
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_L_Pre_Ofs = \
      enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_Y_L_Pre->getPlaneOffsetInBytes(0);
      if (g_DPEumpEnable == 1) {
        LOG_INF("Imem_Buffer_P4_Src_L_Pre, FD: %d\n",
        enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_L_Pre_fd);
        //  enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_L_Pre_Ofs);
      }
       //  ---------------------------------------Dpe_InBuf_SrcImg_Y_R_Pre
       Imem_Buffer_P4_Src_R_Pre.virtAddr = reinterpret_cast<void*> \
       (enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_Y_R_Pre->getBufVA(0));
       enqueData.mDpeConfig.Dpe_InBuf_SrcImg_Y_R_Pre =
       (intptr_t)reinterpret_cast<void*>(Imem_Buffer_P4_Src_R_Pre.virtAddr);
       enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_R_Pre_fd = \
       enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_Y_R_Pre->getPlaneFD(0);
       enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_R_Pre_Ofs = \
       enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_Y_R_Pre-> \
       getPlaneOffsetInBytes(0);
       if (g_DPEumpEnable == 1) {
         LOG_INF("Imem_Buffer_P4_Src_R_Pre , FD: %d\n",
         enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_R_Pre_fd);
         //  enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_R_Pre_Ofs);
       }
       //  ---------------------------------------Dpe_InBuf_P4_L_DV
       Imem_Buffer_P4_L_DV.virtAddr = reinterpret_cast<void*> \
       (enqueData.ConfigBuffer.Dpe_InBuf_P4_L_DV->getBufVA(0));
       enqueData.mDpeConfig.Dpe_InBuf_P4_L_DV =
       (intptr_t)reinterpret_cast<void*>(Imem_Buffer_P4_L_DV.virtAddr);
       enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_P4_L_DV_fd = \
       enqueData.ConfigBuffer.Dpe_InBuf_P4_L_DV->getPlaneFD(0);
       enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_P4_L_DV_Ofs = \
       enqueData.ConfigBuffer.Dpe_InBuf_P4_L_DV->getPlaneOffsetInBytes(0);
       if (g_DPEumpEnable == 1) {
         LOG_INF("Dpe_InBuf_P4_L_DV, FD: %d \n",
         enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_P4_L_DV_fd);
         //  enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_P4_L_DV_Ofs);
       }
       //  ---------------------------------------Dpe_InBuf_P4_R_DV
       Imem_Buffer_P4_R_DV.virtAddr = reinterpret_cast<void*> \
       (enqueData.ConfigBuffer.Dpe_InBuf_P4_R_DV->getBufVA(0));
       enqueData.mDpeConfig.Dpe_InBuf_P4_R_DV =
       (intptr_t)reinterpret_cast<void*>(Imem_Buffer_P4_R_DV.virtAddr);
       enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_P4_R_DV_fd = \
       enqueData.ConfigBuffer.Dpe_InBuf_P4_R_DV->getPlaneFD(0);
       enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_P4_R_DV_Ofs = \
       enqueData.ConfigBuffer.Dpe_InBuf_P4_R_DV->getPlaneOffsetInBytes(0);
       if (g_DPEumpEnable == 1) {
         LOG_INF("Dpe_InBuf_P4_R_DV , FD: %d\n",
         enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_P4_R_DV_fd);
         //  enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_P4_R_DV_Ofs);
       }
    }
  }
  if ((enqueData.mDpeConfig.Dpe_engineSelect == 2) ||
    (enqueData.mDpeConfig.Dpe_engineSelect == 0)) {
    OCC_Size = CAL_ALIGN128(occ_w) * eng_base_h;
    CRM_Size = CAL_ALIGN128(occ_w*2) * eng_base_h;
    GetDVP_FD(enqueData);
  }
  if (enqueData.mDpeConfig.Dpe_engineSelect == 3) {
     GetDVGF_FD(enqueData);
  }

  if (enqueData.mDpeConfig.Dpe_DVSSettings.out_adj_width !=
      enqueData.mDpeConfig.Dpe_DVSSettings.occ_width) {
     enqueData.mDpeConfig.Dpe_DVSSettings.out_adj_dv_en = 1;
  } else {
     enqueData.mDpeConfig.Dpe_DVSSettings.out_adj_dv_en = 0;
  }

  if (enqueData.mDpeConfig.Dpe_DVSSettings.out_adj_width !=
    enqueData.mDpeConfig.Dpe_DVSSettings.dram_out_pitch) {
    enqueData.mDpeConfig.Dpe_DVSSettings.dram_out_pitch_en = 1;
  }
  if (g_DPEumpEnable == 1) {
    LOG_INF("out_adj_width: %d ,dram_out_pitch:%d ,out_pitch_en:%d\n",
    enqueData.mDpeConfig.Dpe_DVSSettings.out_adj_width,
    enqueData.mDpeConfig.Dpe_DVSSettings.dram_out_pitch,
    enqueData.mDpeConfig.Dpe_DVSSettings.dram_out_pitch_en);
  }
  //  Tile mode////
  if (enqueData.mDpeConfig.Dpe_DVSSettings.occ_width > 544) {
    //  Get Total Frame size
    enqueData.mDpeConfig.Dpe_DVSSettings.total_frame_width =
    enqueData.mDpeConfig.Dpe_DVSSettings.occ_width;
    if (g_DPEumpEnable == 1) {
      LOG_INF("total_frame_width: %d\n",
      enqueData.mDpeConfig.Dpe_DVSSettings.total_frame_width);
    }

    enqueData.mDpeConfig.Dpe_DVSSettings.ext_frm_mode_en = 1;
    enqueData.mDpeConfig.Dpe_DVSSettings.dram_out_pitch_en = 1;
    Tile_update = R2TileUpdate(enqueData);
  } else {
    enqueData.mDpeConfig.Dpe_DVSSettings.ext_frm_num = 1;
  }

  if (g_DPEumpEnable == 1) {
    LOG_INF("enqueData g_DPEumpEnable =%x", g_DPEumpEnable);
  }
  if (g_DPEumpEnable == 1)
    enqueData.mDpeConfig.Dpe_RegDump = 1;
  else
    enqueData.mDpeConfig.Dpe_RegDump = 0;

  if (g_DPEumpEnable == 1) {
    LOG_INF("enqueData test Dpe_RegDump =%x\n",
    enqueData.mDpeConfig.Dpe_RegDump);
    LOG_INF("frm_width000 =%x\n",
    enqueData.mDpeConfig.Dpe_DVSSettings.frm_width);
    LOG_INF("frm_height000 =%x\n",
    enqueData.mDpeConfig.Dpe_DVSSettings.frm_height);
  }
  // fill DPERequest
  enqueData.mDpeRequest.m_ReqNum = 1;
  enqueData.mDpeRequest.m_pDpeConfig = &(enqueData.mDpeConfig);


  // fill v4l2_buffer
  enqueData.mV4L2Buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  enqueData.mV4L2Buf.memory = V4L2_MEMORY_USERPTR;
  enqueData.mV4L2Buf.index = 0;
  enqueData.mV4L2Buf.m.userptr = (uint64_t) & (enqueData.mDpeRequest);
  enqueData.mV4L2Buf.length = sizeof(enqueData.mDpeRequest);
  MBOOL bRet = MTRUE;
  if (mDequeThread != NULL && mInitState == MTRUE) {
    if (g_DPEumpEnable == 1) {
      LOG_INF("EGNenque mVideoFd(%d) VIDIOC_QBUF =%d  \n",
      mVideoFd, VIDIOC_QBUF);
    }
    if (-1 == ioctl(mVideoFd, VIDIOC_QBUF, &(enqueData.mV4L2Buf))) {
      if (g_DPEumpEnable == 1) {
        LOG_INF("VIDIOC_QBUF(%d):%s", errno, strerror(errno));
      }
      return MFALSE;
    }
    if (g_DPEumpEnable == 1) {
      LOG_INF("start signalDeque\n");
    }

     mDequeThread->signalDeque(enqueData);
  }
  {
    const auto* pRequest =
      reinterpret_cast<DPE_Request*>(enqueData.mV4L2Buf.m.userptr);
    if (g_DPEumpEnable == 1) {
      LOG_INF("EGNenque userptr(%p)\n"
            "userptr->m_ReqNum addr(%llx) value(%u)\n"
            "userptr->m_pDpeConfig addr(%llx)\n"
            "userptr->m_pDpeConfig->Dpe_engineSelect addr(%llx)value(%u)",
            pRequest,
            (uint64_t) & pRequest->m_ReqNum, pRequest->m_ReqNum,
            (uint64_t) & pRequest->m_pDpeConfig,
            (uint64_t) & pRequest->m_pDpeConfig->Dpe_engineSelect,
            pRequest->m_pDpeConfig->Dpe_engineSelect);
    }
  }
  LOG_INF("DPE enque -");
  return bRet;
}

MVOID DPEV4L2Stream::destroyInstance() {
  delete this;
}
/*******************************************************************************
 * DequeThread
 ********************************************************************************/

DPEV4L2Stream::DequeThread::DequeThread(int videoFd)
    : mVideoFd(videoFd), mStop(MFALSE), m_nfds(1) {
}

DPEV4L2Stream::DequeThread::~DequeThread() {}

void DPEV4L2Stream::DequeThread::run() {
  mThread = std::thread(&DPEV4L2Stream::DequeThread::threadEntry, this);
}

void DPEV4L2Stream::DequeThread::threadEntry() {
  if (!readyToRun())
    return;

  while (true) {
    if (!threadLoop()) {
      break;
    }
  }
}

bool DPEV4L2Stream::DequeThread::readyToRun() {
  return true;
}

MVOID DPEV4L2Stream::DequeThread::signalDeque(const DPEParamV4L2& enqueData) {
  std::lock_guard<std::mutex> lock(mThreadMutex);
  mParamQueue.push(enqueData);
  mThreadCondition.notify_one();
}

MVOID DPEV4L2Stream::DequeThread::signalStop() {
  std::lock_guard<std::mutex> lock(mThreadMutex);
  LOG_INF("Signal Stop");
  mStop = MTRUE;
  mThreadCondition.notify_one();
}

bool DPEV4L2Stream::DequeThread::threadLoop() {
  LOG_INF("DPENode::DequeThread::threadLoop");
  DPEParamV4L2 param;
  while (waitParam(param)) {
    processParam(param);
  }
  return MFALSE;
}

MBOOL DPEV4L2Stream::DequeThread::waitParam(DPEParamV4L2& param) {
  std::unique_lock<std::mutex> lock(mThreadMutex);
  MBOOL bRet = MTRUE, done = MFALSE;

  if (g_DPEumpEnable == 1) {
    LOG_INF("DPE waitParam 1");
  }
  while (!done) {
    if (g_DPEumpEnable == 1) {
      LOG_INF("DPE waitParam 1_1 size =%d,mStop=%d ",
      mParamQueue.size(), mStop);
    }
    if (mParamQueue.size()) {
      param = mParamQueue.front();
      mParamQueue.pop();
      bRet = MTRUE;
      done = MTRUE;
    } else if (mStop) {
      bRet = MFALSE;
      done = MTRUE;
    } else {
      mThreadCondition.wait(lock);
    }
  }

  return bRet;
}


bool DPEV4L2Stream::DequeThread:: \
  DPE_Kernel_DumpReg(struct DPE_Config_V2 * cfg,
                     struct dpe_ctrl_meta * ctrl_meta) {
  char file_name[512] = "\0";
  char* DPE_name = "REG_DPE_dpe.reg";
  FILE* fptr = NULL;

  unsigned int * ptr = NULL;
  unsigned int DPE_return = 1;

  ptr = (unsigned int *) malloc(sizeof(unsigned int) * 912);

  if (ptr == NULL) {
    return 0;
  }

  // LOG_INF("DPE_Kernel_DumpReg size = %d \n", sizeof(struct (cfg)));

  // LOG_INF("1 DVS_CTRL00(0x%x)", cfg->DPE_Kernel_DpeConfig.DVS_CTRL00);
  // LOG_INF("1 DVS_CTRL01(0x%x)", cfg->DPE_Kernel_DpeConfig.DVS_CTRL01);
  // LOG_INF("DPE Config Info\n");
  /* DPE Config0 */

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_CTRL00_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_CTRL00);
  // RegisterDump[0] = cfg->DPE_Kernel_DpeConfig.DVS_CTRL00;
  ptr[0] = cfg->DPE_Kernel_DpeConfig.DVS_CTRL00;


  // memcpy(ptr, &(cfg->DPE_Kernel_DpeConfig.DVS_CTRL00),1);
  // LOG_INF("2 DVS_CTRL01(0x%x)", ptr[0]);

	/*LOG_INF("1 Registerdump[0](0x%x)", RegisterDump[0] );
	LOG_INF("1 DVS_CTRL00(0x%x)", *ptr );
	LOG_INF("1 DVS_CTRL00(0x%x)", ptr[0] );
	LOG_INF("1 DVS_CTRL00(0x%x)", ptr[1] );
	LOG_INF("1 DVS_CTRL00(0x%x)", &ptr );*/

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_CTRL01_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_CTRL01);
  ptr[1] = cfg->DPE_Kernel_DpeConfig.DVS_CTRL01;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_CTRL02_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_CTRL02);
  ptr[2] = cfg->DPE_Kernel_DpeConfig.DVS_CTRL02;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_CTRL03_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_CTRL03);
  ptr[3] = cfg->DPE_Kernel_DpeConfig.DVS_CTRL03;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_CTRL06_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_CTRL06);
  ptr[6] = cfg->DPE_Kernel_DpeConfig.DVS_CTRL06;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_CTRL07_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_CTRL07);
  ptr[7] = cfg->DPE_Kernel_DpeConfig.DVS_CTRL07;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_IRQ_00_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_IRQ_00);
  ptr[16] = cfg->DPE_Kernel_DpeConfig.DVS_IRQ_00;

  ptr[17] = cfg->DPE_Kernel_DpeConfig.DVS_IRQ_01;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_CTRL_STATUS0_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_CTRL_STATUS0);
  ptr[20] = cfg->DPE_Kernel_DpeConfig.DVS_CTRL_STATUS0;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_CTRL_STATUS2_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_CTRL_STATUS2);
  ptr[22] = cfg->DPE_Kernel_DpeConfig.DVS_CTRL_STATUS2;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_IRQ_STATUS_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_IRQ_STATUS);
  ptr[23] = cfg->DPE_Kernel_DpeConfig.DVS_IRQ_STATUS;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_FRM_STATUS0_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_FRM_STATUS0);
  ptr[24] = cfg->DPE_Kernel_DpeConfig.DVS_FRM_STATUS0;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_FRM_STATUS1_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_FRM_STATUS1);
  ptr[25] = cfg->DPE_Kernel_DpeConfig.DVS_FRM_STATUS1;

  ptr[26] = cfg->DPE_Kernel_DpeConfig.DVS_FRM_STATUS2;

  ptr[27] = cfg->DPE_Kernel_DpeConfig.DVS_FRM_STATUS3;

  ptr[28] = cfg->DPE_Kernel_DpeConfig.DVS_FRM_STATUS4;

  ptr[29] = cfg->DPE_Kernel_DpeConfig.DVS_EXT_STATUS0;

  ptr[30] = cfg->DPE_Kernel_DpeConfig.DVS_EXT_STATUS1;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_CUR_STATUS_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_CUR_STATUS);
  ptr[32] = cfg->DPE_Kernel_DpeConfig.DVS_CUR_STATUS;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_CTRL_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_SRC_CTRL);
  ptr[33] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_CTRL;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_CRC_CTRL_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_CRC_CTRL);
  ptr[34] = cfg->DPE_Kernel_DpeConfig.DVS_CRC_CTRL;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_CRC_IN_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_CRC_IN);
  ptr[35] = cfg->DPE_Kernel_DpeConfig.DVS_CRC_IN;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_DRAM_STA0_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_DRAM_STA0);
  ptr[36] = cfg->DPE_Kernel_DpeConfig.DVS_DRAM_STA0;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_DRAM_STA1_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_DRAM_STA1);
  ptr[37] = cfg->DPE_Kernel_DpeConfig.DVS_DRAM_STA1;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_DRAM_ULT_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_DRAM_ULT);
  ptr[38] = cfg->DPE_Kernel_DpeConfig.DVS_DRAM_ULT;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_DRAM_PITCH_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_DRAM_PITCH);
  ptr[39] = cfg->DPE_Kernel_DpeConfig.DVS_DRAM_PITCH;

  ptr[40] = cfg->DPE_Kernel_DpeConfig.DVS_DRAM_PITCH1;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_00_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_SRC_00);
  ptr[64] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_00;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_01_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_SRC_01);
  ptr[65] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_01;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_02_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_SRC_02);
  ptr[66] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_02;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_03_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_SRC_03);
  ptr[67] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_03;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_04_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_SRC_04);
  ptr[68] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_04;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_05_L_FRM0_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_SRC_05_L_FRM0);
  ptr[69] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_05_L_FRM0;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_06_L_FRM1_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_SRC_06_L_FRM1);
  ptr[70] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_06_L_FRM1;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_07_L_FRM2_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_SRC_07_L_FRM2);
  ptr[71] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_07_L_FRM2;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_08_L_FRM3_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_SRC_08_L_FRM3);
  ptr[72] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_08_L_FRM3;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_09_R_FRM0_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_SRC_09_R_FRM0);
  ptr[73] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_09_R_FRM0;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_10_R_FRM1_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_SRC_10_R_FRM1);
  ptr[74] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_10_R_FRM1;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_11_R_FRM2_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_SRC_11_R_FRM2);
  ptr[75] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_11_R_FRM2;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_12_R_FRM3_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_SRC_12_R_FRM3);
  ptr[76] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_12_R_FRM3;

  //  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_13_L_VMAP0_HW),
  //  cfg->DPE_Kernel_DpeConfig.DVS_SRC_13_L_VMAP0);
  ptr[77] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_13_Hist0;

  //  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_14_L_VMAP1_HW),
  //  cfg->DPE_Kernel_DpeConfig.DVS_SRC_14_L_VMAP1);
  ptr[78] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_14_Hist1;

  //  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_15_L_VMAP2_HW),
  //  cfg->DPE_Kernel_DpeConfig.DVS_SRC_15_L_VMAP2);
  ptr[79] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_15_Hist2;

  //  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_16_L_VMAP3_HW),
  //  cfg->DPE_Kernel_DpeConfig.DVS_SRC_16_L_VMAP3);
  ptr[80] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_16_Hist3;

  //  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_17_R_VMAP0_HW),
  //  cfg->DPE_Kernel_DpeConfig.DVS_SRC_17_R_VMAP0);
  ptr[81] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_17_OCCDV_EXT0;

  //  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_18_R_VMAP1_HW),
  //  cfg->DPE_Kernel_DpeConfig.DVS_SRC_18_R_VMAP1);
  ptr[82] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_18_OCCDV_EXT1;

  //  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_19_R_VMAP2_HW),
  //  cfg->DPE_Kernel_DpeConfig.DVS_SRC_19_R_VMAP2);
  ptr[83] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_19_OCCDV_EXT2;

  //  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_20_R_VMAP3_HW),
  //  cfg->DPE_Kernel_DpeConfig.DVS_SRC_20_R_VMAP3);
  ptr[84] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_20_OCCDV_EXT3;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_21_P4_L_DV_ADR_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_SRC_21_P4_L_DV_ADR);
  ptr[85] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_21_P4_L_DV_ADR;

  //  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_26_OCCDV0_HW),
  //  cfg->DPE_Kernel_DpeConfig.DVS_SRC_26_OCCDV0);
  ptr[86] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_22_OCCDV0;
  ptr[87] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_23_OCCDV1;
  ptr[88] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_24_OCCDV2;
  ptr[89] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_25_OCCDV3;
  ptr[90] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_26_P4_R_DV_ADR;

  //  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_27_OCCDV1_HW),
  //  cfg->DPE_Kernel_DpeConfig.DVS_SRC_27_OCCDV1);
  ptr[91] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_27;

  //  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_28_OCCDV2_HW),
  //  cfg->DPE_Kernel_DpeConfig.DVS_SRC_28_OCCDV2);
  ptr[92] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_28;

  //  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_29_OCCDV3_HW),
  //  cfg->DPE_Kernel_DpeConfig.DVS_SRC_29_OCCDV3);
  ptr[93] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_29;

  //  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_34_P4_R_DV_ADR_HW),
  //  cfg->DPE_Kernel_DpeConfig.DVS_SRC_34_P4_R_DV_ADR);
  ptr[94] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_30;
  ptr[95] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_31;
  ptr[96] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_32;
  ptr[97] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_33;
  ptr[98] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_34;
  ptr[99] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_35;
  ptr[100] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_36;
  ptr[101] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_37;
  ptr[102] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_38;
  ptr[103] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_39;
  ptr[104] = cfg->DPE_Kernel_DpeConfig.DVS_FIX_HIST_ADR;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_CRC_OUT_0_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_CRC_OUT_0);
  ptr[112] = cfg->DPE_Kernel_DpeConfig.DVS_CRC_OUT_0;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_CRC_OUT_1_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_CRC_OUT_1);
  ptr[113] = cfg->DPE_Kernel_DpeConfig.DVS_CRC_OUT_1;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_CRC_OUT_2_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_CRC_OUT_2);
  ptr[114] = cfg->DPE_Kernel_DpeConfig.DVS_CRC_OUT_2;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_CRC_OUT_3_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_CRC_OUT_3);
  ptr[115] = cfg->DPE_Kernel_DpeConfig.DVS_CRC_OUT_3;
  ptr[116] = cfg->DPE_Kernel_DpeConfig.DVS_DRAM_SEC_0;
  ptr[117] = cfg->DPE_Kernel_DpeConfig.DVS_DRAM_SEC_1;
  ptr[118] = cfg->DPE_Kernel_DpeConfig.DVS_DRAM_SEC_2;
  ptr[128] = cfg->DPE_Kernel_DpeConfig.DVS_DEQ_FORCE;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_CTRL_RESERVED_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_CTRL_RESERVED);
  ptr[190] = cfg->DPE_Kernel_DpeConfig.DVS_CTRL_RESERVED;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_CTRL_ATPG_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_CTRL_ATPG);
  ptr[191] = cfg->DPE_Kernel_DpeConfig.DVS_CTRL_ATPG;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_00_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_00);
  ptr[192] = cfg->DPE_Kernel_DpeConfig.DVS_ME_00;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_01_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_01);
  ptr[193] = cfg->DPE_Kernel_DpeConfig.DVS_ME_01;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_02_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_02);
  ptr[194] = cfg->DPE_Kernel_DpeConfig.DVS_ME_02;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_03_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_03);
  ptr[195] = cfg->DPE_Kernel_DpeConfig.DVS_ME_03;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_04_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_04);
  ptr[196] = cfg->DPE_Kernel_DpeConfig.DVS_ME_04;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_05_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_05);
  ptr[197] = cfg->DPE_Kernel_DpeConfig.DVS_ME_05;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_06_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_06);
  ptr[198] = cfg->DPE_Kernel_DpeConfig.DVS_ME_06;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_07_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_07);
  ptr[199] = cfg->DPE_Kernel_DpeConfig.DVS_ME_07;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_08_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_08);
  ptr[200] = cfg->DPE_Kernel_DpeConfig.DVS_ME_08;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_09_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_09);
  ptr[201] = cfg->DPE_Kernel_DpeConfig.DVS_ME_09;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_10_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_10);
  ptr[202] = cfg->DPE_Kernel_DpeConfig.DVS_ME_10;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_11_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_11);
  ptr[203] = cfg->DPE_Kernel_DpeConfig.DVS_ME_11;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_12_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_12);
  ptr[204] = cfg->DPE_Kernel_DpeConfig.DVS_ME_12;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_13_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_13);
  ptr[205] = cfg->DPE_Kernel_DpeConfig.DVS_ME_13;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_14_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_14);
  ptr[206] = cfg->DPE_Kernel_DpeConfig.DVS_ME_14;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_15_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_15);
  ptr[207] = cfg->DPE_Kernel_DpeConfig.DVS_ME_15;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_16_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_16);
  ptr[208] = cfg->DPE_Kernel_DpeConfig.DVS_ME_16;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_17_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_17);
  ptr[209] = cfg->DPE_Kernel_DpeConfig.DVS_ME_17;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_18_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_18);
  ptr[210] = cfg->DPE_Kernel_DpeConfig.DVS_ME_18;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_19_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_19);
  ptr[211] = cfg->DPE_Kernel_DpeConfig.DVS_ME_19;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_20_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_20);
  ptr[212] = cfg->DPE_Kernel_DpeConfig.DVS_ME_20;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_21_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_21);
  ptr[213] = cfg->DPE_Kernel_DpeConfig.DVS_ME_21;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_22_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_22);
  ptr[214] = cfg->DPE_Kernel_DpeConfig.DVS_ME_22;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_23_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_23);
  ptr[215] = cfg->DPE_Kernel_DpeConfig.DVS_ME_23;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_24_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_24);
  ptr[216] = cfg->DPE_Kernel_DpeConfig.DVS_ME_24;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_25_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_25);
  ptr[217] = cfg->DPE_Kernel_DpeConfig.DVS_ME_25;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_26_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_26);
  ptr[218] = cfg->DPE_Kernel_DpeConfig.DVS_ME_26;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_27_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_27);
  ptr[219] = cfg->DPE_Kernel_DpeConfig.DVS_ME_27;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_28_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_28);
  ptr[220] = cfg->DPE_Kernel_DpeConfig.DVS_ME_28;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_29_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_29);
  ptr[221] = cfg->DPE_Kernel_DpeConfig.DVS_ME_29;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_30_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_30);
  ptr[222] = cfg->DPE_Kernel_DpeConfig.DVS_ME_30;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_31_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_31);
  ptr[223] = cfg->DPE_Kernel_DpeConfig.DVS_ME_31;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_32_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_32);
  ptr[224] = cfg->DPE_Kernel_DpeConfig.DVS_ME_32;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_33_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_33);
  ptr[225] = cfg->DPE_Kernel_DpeConfig.DVS_ME_33;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_34_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_34);
  ptr[226] = cfg->DPE_Kernel_DpeConfig.DVS_ME_34;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_35_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_35);
  ptr[227] = cfg->DPE_Kernel_DpeConfig.DVS_ME_35;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_36_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_36);
  ptr[228] = cfg->DPE_Kernel_DpeConfig.DVS_ME_36;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_37_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_37);
  ptr[229] = cfg->DPE_Kernel_DpeConfig.DVS_ME_37;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_38_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_38);
  ptr[230] = cfg->DPE_Kernel_DpeConfig.DVS_ME_38;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_39_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_39);
  ptr[231] = cfg->DPE_Kernel_DpeConfig.DVS_ME_39;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_DEBUG_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_DEBUG);
  ptr[253] = cfg->DPE_Kernel_DpeConfig.DVS_DEBUG;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_RESERVED_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_RESERVED);
  ptr[254] = cfg->DPE_Kernel_DpeConfig.DVS_ME_RESERVED;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_ATPG_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_ATPG);
  ptr[255] = cfg->DPE_Kernel_DpeConfig.DVS_ME_ATPG;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_40_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_40);
  ptr[256] = cfg->DPE_Kernel_DpeConfig.DVS_ME_40;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_41_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_41);
  ptr[257] = cfg->DPE_Kernel_DpeConfig.DVS_ME_41;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_42_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_42);
  ptr[258] = cfg->DPE_Kernel_DpeConfig.DVS_ME_42;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_43_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_43);
  ptr[259] = cfg->DPE_Kernel_DpeConfig.DVS_ME_43;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_44_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_44);
  ptr[260] = cfg->DPE_Kernel_DpeConfig.DVS_ME_44;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_45_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_45);
  ptr[261] = cfg->DPE_Kernel_DpeConfig.DVS_ME_45;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_46_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_46);
  ptr[262] = cfg->DPE_Kernel_DpeConfig.DVS_ME_46;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_47_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_47);
  ptr[263] = cfg->DPE_Kernel_DpeConfig.DVS_ME_47;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_48_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_48);
  ptr[264] = cfg->DPE_Kernel_DpeConfig.DVS_ME_48;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_49_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_49);
  ptr[265] = cfg->DPE_Kernel_DpeConfig.DVS_ME_49;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_50_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_50);
  ptr[266] = cfg->DPE_Kernel_DpeConfig.DVS_ME_50;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_51_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_51);
  ptr[267] = cfg->DPE_Kernel_DpeConfig.DVS_ME_51;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_52_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_52);
  ptr[268] = cfg->DPE_Kernel_DpeConfig.DVS_ME_52;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_53_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_53);
  ptr[269] = cfg->DPE_Kernel_DpeConfig.DVS_ME_53;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_54_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_54);
  ptr[270] = cfg->DPE_Kernel_DpeConfig.DVS_ME_54;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_55_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_55);
  ptr[271] = cfg->DPE_Kernel_DpeConfig.DVS_ME_55;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_56_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_56);
  ptr[272] = cfg->DPE_Kernel_DpeConfig.DVS_ME_56;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_57_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_57);
  ptr[273] = cfg->DPE_Kernel_DpeConfig.DVS_ME_57;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_58_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_58);
  ptr[274] = cfg->DPE_Kernel_DpeConfig.DVS_ME_58;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_ME_59_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_ME_59);
  ptr[275] = cfg->DPE_Kernel_DpeConfig.DVS_ME_59;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_PQ_0_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_0);
  ptr[384] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_0;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_PQ_1_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_1);
  ptr[385] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_1;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_PQ_2_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_2);
  ptr[386] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_2;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_PQ_3_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_3);
  ptr[387] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_3;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_PQ_4_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_4);
  ptr[388] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_4;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_PQ_5_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_5);
  ptr[389] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_5;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_PQ_10_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_10);
  ptr[394] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_10;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_PQ_11_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_11);
  ptr[395] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_11;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_PQ_12_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_12);
  ptr[396] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_12;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_ATPG_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_ATPG);
  ptr[397] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_ATPG;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_HIST0_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST0);
  ptr[400] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST0;
  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_HIST1_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST1);
  ptr[401] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST1;
  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_HIST2_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST2);
  ptr[402] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST2;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_HIST3_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST3);
  ptr[403] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST3;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_HIST4_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST4);
  ptr[404] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST4;
  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_HIST5_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST5);
  ptr[405] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST5;
  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_HIST6_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST6);
  ptr[406] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST6;
  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_HIST7_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST7);
  ptr[407] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST7;
  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_HIST8_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST8);
  ptr[408] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST8;
  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_HIST9_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST9);
  ptr[409] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST9;
  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_HIST10_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST10);
  ptr[410] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST10;
  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_HIST11_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST11);
  ptr[411] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST11;
  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_HIST12_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST12);
  ptr[412] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST12;
  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_HIST13_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST13);
  ptr[413] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST13;
  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_HIST14_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST14);
  ptr[414] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST14;
  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_HIST15_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST15);
  ptr[415] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST15;
  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_HIST16_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST16);
  ptr[416] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST16;
  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_HIST17_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST17);
  ptr[417] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST17;
  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_HIST18_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST18);
  ptr[418] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_HIST18;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CTRL00_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CTRL00);
  ptr[512] = cfg->DPE_Kernel_DpeConfig.DVP_CTRL00;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CTRL01_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CTRL01);
  ptr[513] = cfg->DPE_Kernel_DpeConfig.DVP_CTRL01;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CTRL02_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CTRL02);
  ptr[514] = cfg->DPE_Kernel_DpeConfig.DVP_CTRL02;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CTRL03_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CTRL03);
  ptr[515] = cfg->DPE_Kernel_DpeConfig.DVP_CTRL03;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CTRL04_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CTRL04);
  ptr[516] = cfg->DPE_Kernel_DpeConfig.DVP_CTRL04;

  ptr[517] = cfg->DPE_Kernel_DpeConfig.DVP_CTRL05;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CTRL07_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CTRL07);
  ptr[519] = cfg->DPE_Kernel_DpeConfig.DVP_CTRL07;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_IRQ_00_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_IRQ_00);
  ptr[528] = cfg->DPE_Kernel_DpeConfig.DVP_IRQ_00;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_IRQ_01_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_IRQ_01);
  ptr[529] = cfg->DPE_Kernel_DpeConfig.DVP_IRQ_01;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CTRL_STATUS0_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CTRL_STATUS0);
  ptr[532] = cfg->DPE_Kernel_DpeConfig.DVP_CTRL_STATUS0;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CTRL_STATUS1_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CTRL_STATUS1);
  ptr[533] = cfg->DPE_Kernel_DpeConfig.DVP_CTRL_STATUS1;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_IRQ_STATUS_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_IRQ_STATUS);
  ptr[535] = cfg->DPE_Kernel_DpeConfig.DVP_IRQ_STATUS;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_FRM_STATUS0_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_FRM_STATUS0);
  ptr[536] = cfg->DPE_Kernel_DpeConfig.DVP_FRM_STATUS0;

  ptr[537] = cfg->DPE_Kernel_DpeConfig.DVP_FRM_STATUS1;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_FRM_STATUS2_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_FRM_STATUS2);
  ptr[538] = cfg->DPE_Kernel_DpeConfig.DVP_FRM_STATUS2;

  ptr[539] = cfg->DPE_Kernel_DpeConfig.DVP_FRM_STATUS3;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CUR_STATUS_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CUR_STATUS);
  ptr[540] = cfg->DPE_Kernel_DpeConfig.DVP_CUR_STATUS;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_00_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_00);
  ptr[544] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_00;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_01_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_01);
  ptr[545] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_01;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_02_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_02);
  ptr[546] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_02;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_03_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_03);
  ptr[547] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_03;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_04_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_04);
  ptr[548] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_04;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_05_Y_FRM0_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_05_Y_FRM0);
  ptr[549] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_05_Y_FRM0;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_06_Y_FRM1_HW),
   cfg->DPE_Kernel_DpeConfig.DVP_SRC_06_Y_FRM1);*/
  ptr[550] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_06_Y_FRM1;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_07_Y_FRM2_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_07_Y_FRM2);*/
  ptr[551] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_07_Y_FRM2;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_08_Y_FRM3_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_08_Y_FRM3);*/
  ptr[552] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_08_Y_FRM3;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_09_C_FRM0_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_09_C_FRM0);*/
  ptr[553] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_09_C_FRM0;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_10_C_FRM1_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_10_C_FRM1);*/
  ptr[554] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_10_C_FRM1;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_11_C_FRM2_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_11_C_FRM2);*/
  ptr[555] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_11_C_FRM2;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_12_C_FRM3_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_12_C_FRM3);*/
  ptr[556] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_12_C_FRM3;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_13_OCCDV0_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_13_OCCDV0);*/
  ptr[557] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_13_OCCDV0;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_14_OCCDV1_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_14_OCCDV1);*/
  ptr[558] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_14_OCCDV1;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_15_OCCDV2_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_15_OCCDV2);*/
  ptr[559] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_15_OCCDV2;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_16_OCCDV3_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_16_OCCDV3);*/
  ptr[560] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_16_OCCDV3;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_17_CRM_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_17_CRM);*/
  ptr[561] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_17_CRM;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_18_ASF_RMDV_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_18_ASF_RMDV);*/
  ptr[562] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_18_ASF_RMDV;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_19_ASF_RDDV_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_19_ASF_RDDV);*/
  ptr[563] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_19_ASF_RDDV;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_20_ASF_DV0_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_20_ASF_DV0);*/
  ptr[564] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_20_ASF_DV0;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_21_ASF_DV1_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_21_ASF_DV1);*/
  ptr[565] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_21_ASF_DV1;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_22_ASF_DV2_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_22_ASF_DV2);*/
  ptr[566] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_22_ASF_DV2;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_23_ASF_DV3_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_23_ASF_DV3);*/
  ptr[567] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_23_ASF_DV3;

  ptr[568] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_24_WMF_RDDV;
  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_24_WMF_HFDV_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_24_WMF_HFDV);*/
  ptr[569] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_25_WMF_HFDV;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_25_WMF_DV0_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_25_WMF_DV0);*/
  ptr[570] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_26_WMF_DV0;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_26_WMF_DV1_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_26_WMF_DV1);*/
  ptr[571] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_27_WMF_DV1;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_27_WMF_DV2_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_27_WMF_DV2);*/
  ptr[572] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_28_WMF_DV2;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_28_WMF_DV3_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_28_WMF_DV3);*/
  ptr[573] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_29_WMF_DV3;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CORE_00_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CORE_00);*/
  ptr[576] = cfg->DPE_Kernel_DpeConfig.DVP_CORE_00;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CORE_01_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CORE_01);*/
  ptr[577] = cfg->DPE_Kernel_DpeConfig.DVP_CORE_01;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CORE_02_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CORE_02);*/
  ptr[578] = cfg->DPE_Kernel_DpeConfig.DVP_CORE_02;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CORE_03_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CORE_03);*/
  ptr[579] = cfg->DPE_Kernel_DpeConfig.DVP_CORE_03;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CORE_04_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CORE_04);*/
  ptr[580] = cfg->DPE_Kernel_DpeConfig.DVP_CORE_04;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CORE_05_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CORE_05);*/
  ptr[581] = cfg->DPE_Kernel_DpeConfig.DVP_CORE_05;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CORE_06_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CORE_06);*/
  ptr[582] = cfg->DPE_Kernel_DpeConfig.DVP_CORE_06;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CORE_07_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CORE_07);*/
  ptr[583] = cfg->DPE_Kernel_DpeConfig.DVP_CORE_07;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CORE_08_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CORE_08);*/
  ptr[584] = cfg->DPE_Kernel_DpeConfig.DVP_CORE_08;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CORE_09_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CORE_09);*/
  ptr[585] = cfg->DPE_Kernel_DpeConfig.DVP_CORE_09;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CORE_10_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CORE_10);*/
  ptr[586] = cfg->DPE_Kernel_DpeConfig.DVP_CORE_10;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CORE_11_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CORE_11);*/
  ptr[587] = cfg->DPE_Kernel_DpeConfig.DVP_CORE_11;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CORE_12_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CORE_12);*/
  ptr[588] = cfg->DPE_Kernel_DpeConfig.DVP_CORE_12;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CORE_13_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CORE_13);*/
  ptr[589] = cfg->DPE_Kernel_DpeConfig.DVP_CORE_13;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CORE_14_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CORE_14);*/
  ptr[590] = cfg->DPE_Kernel_DpeConfig.DVP_CORE_14;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CORE_15_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CORE_15);*/
  ptr[591] = cfg->DPE_Kernel_DpeConfig.DVP_CORE_15;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CORE_16_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CORE_16);*/
  ptr[592] = cfg->DPE_Kernel_DpeConfig.DVP_CORE_16;
  ptr[593] = cfg->DPE_Kernel_DpeConfig.DVP_CORE_17;
  ptr[594] = cfg->DPE_Kernel_DpeConfig.DVP_CORE_18;
  ptr[595] = cfg->DPE_Kernel_DpeConfig.DVP_CORE_19;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_CTRL_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_CTRL);*/
  ptr[637] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_CTRL;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CTRL_RESERVED_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CTRL_RESERVED);*/
  ptr[638] = cfg->DPE_Kernel_DpeConfig.DVP_CTRL_RESERVED;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CTRL_ATPG_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CTRL_ATPG);*/
  ptr[639] = cfg->DPE_Kernel_DpeConfig.DVP_CTRL_ATPG;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CRC_OUT_0_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CRC_OUT_0);*/
  ptr[640] = cfg->DPE_Kernel_DpeConfig.DVP_CRC_OUT_0;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CRC_OUT_1_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CRC_OUT_1);*/
  ptr[641] = cfg->DPE_Kernel_DpeConfig.DVP_CRC_OUT_1;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CRC_OUT_2_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CRC_OUT_2);*/
  ptr[642] = cfg->DPE_Kernel_DpeConfig.DVP_CRC_OUT_2;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CRC_CTRL_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CRC_CTRL);*/
  ptr[664] = cfg->DPE_Kernel_DpeConfig.DVP_CRC_CTRL;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CRC_OUT_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CRC_OUT);*/
  ptr[665] = cfg->DPE_Kernel_DpeConfig.DVP_CRC_OUT;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CRC_IN_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CRC_IN);*/
  ptr[667] = cfg->DPE_Kernel_DpeConfig.DVP_CRC_IN;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_DRAM_STA_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_DRAM_STA);*/
  ptr[668] = cfg->DPE_Kernel_DpeConfig.DVP_DRAM_STA;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_DRAM_ULT_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_DRAM_ULT);*/
  ptr[669] = cfg->DPE_Kernel_DpeConfig.DVP_DRAM_ULT;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_DRAM_PITCH_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_DRAM_PITCH);*/
  ptr[670] = cfg->DPE_Kernel_DpeConfig.DVP_DRAM_PITCH;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CORE_CRC_IN_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CORE_CRC_IN);*/
  ptr[671] = cfg->DPE_Kernel_DpeConfig.DVP_DRAM_SEC_0;
  ptr[672] = cfg->DPE_Kernel_DpeConfig.DVP_DRAM_SEC_1;
  ptr[675] = cfg->DPE_Kernel_DpeConfig.DVP_CORE_CRC_IN;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_EXT_SRC_13_OCCDV0_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_EXT_SRC_13_OCCDV0);*/
  ptr[749] = cfg->DPE_Kernel_DpeConfig.DVP_EXT_SRC_13_OCCDV0;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_EXT_SRC_14_OCCDV1_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_EXT_SRC_14_OCCDV1);*/
  ptr[750] = cfg->DPE_Kernel_DpeConfig.DVP_EXT_SRC_14_OCCDV1;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_EXT_SRC_15_OCCDV2_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_EXT_SRC_15_OCCDV2);*/
  ptr[751] = cfg->DPE_Kernel_DpeConfig.DVP_EXT_SRC_15_OCCDV2;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_EXT_SRC_16_OCCDV3_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_EXT_SRC_16_OCCDV3);*/
  ptr[752] = cfg->DPE_Kernel_DpeConfig.DVP_EXT_SRC_16_OCCDV3;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_EXT_SRC_18_ASF_RMDV_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_EXT_SRC_18_ASF_RMDV);*/
  ptr[754] = cfg->DPE_Kernel_DpeConfig.DVP_EXT_SRC_18_ASF_RMDV;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_EXT_SRC_19_ASF_RDDV_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_EXT_SRC_19_ASF_RDDV);*/
  ptr[755] = cfg->DPE_Kernel_DpeConfig.DVP_EXT_SRC_19_ASF_RDDV;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_EXT_SRC_20_ASF_DV0_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_EXT_SRC_20_ASF_DV0);*/
  ptr[756] = cfg->DPE_Kernel_DpeConfig.DVP_EXT_SRC_20_ASF_DV0;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_EXT_SRC_21_ASF_DV1_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_EXT_SRC_21_ASF_DV1);*/
  ptr[757] = cfg->DPE_Kernel_DpeConfig.DVP_EXT_SRC_21_ASF_DV1;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_EXT_SRC_22_ASF_DV2_HW),
          cfg->DPE_Kernel_DpeConfig.DVP_EXT_SRC_22_ASF_DV2);*/
  ptr[758] = cfg->DPE_Kernel_DpeConfig.DVP_EXT_SRC_22_ASF_DV2;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_EXT_SRC_23_ASF_DV3_HW),
          cfg->DPE_Kernel_DpeConfig.DVP_EXT_SRC_23_ASF_DV3);*/
  ptr[759] = cfg->DPE_Kernel_DpeConfig.DVP_EXT_SRC_23_ASF_DV3;
  ptr[760] = cfg->DPE_Kernel_DpeConfig.DVP_EXT_SRC_24_WMF_RD_DV_ADR;
  ptr[768] = cfg->DPE_Kernel_DpeConfig.DVGF_CTRL_00;
  ptr[769] = cfg->DPE_Kernel_DpeConfig.DVGF_CTRL_01;
  ptr[770] = cfg->DPE_Kernel_DpeConfig.DVGF_CTRL_02;
  ptr[771] = cfg->DPE_Kernel_DpeConfig.DVGF_CTRL_03;
  ptr[773] = cfg->DPE_Kernel_DpeConfig.DVGF_CTRL_05;
  ptr[775] = cfg->DPE_Kernel_DpeConfig.DVGF_CTRL_07;
  ptr[776] = cfg->DPE_Kernel_DpeConfig.DVGF_IRQ_00;
  ptr[777] = cfg->DPE_Kernel_DpeConfig.DVGF_IRQ_01;
  ptr[780] = cfg->DPE_Kernel_DpeConfig.DVGF_CTRL_STATUS0;
  ptr[781] = cfg->DPE_Kernel_DpeConfig.DVGF_CTRL_STATUS1;
  ptr[783] = cfg->DPE_Kernel_DpeConfig.DVGF_IRQ_STATUS;
  ptr[784] = cfg->DPE_Kernel_DpeConfig.DVGF_FRM_STATUS;
  ptr[785] = cfg->DPE_Kernel_DpeConfig.DVGF_CUR_STATUS;
  ptr[788] = cfg->DPE_Kernel_DpeConfig.DVGF_CRC_CTRL;
  ptr[789] = cfg->DPE_Kernel_DpeConfig.DVGF_CRC_OUT;
  ptr[790] = cfg->DPE_Kernel_DpeConfig.DVGF_CRC_IN;
  ptr[791] = cfg->DPE_Kernel_DpeConfig.DVGF_CRC_OUT_0;
  ptr[792] = cfg->DPE_Kernel_DpeConfig.DVGF_CRC_OUT_1;
  ptr[793] = cfg->DPE_Kernel_DpeConfig.DVGF_CRC_OUT_2;
  ptr[794] = cfg->DPE_Kernel_DpeConfig.DVGF_CORE_CRC_IN;
  ptr[796] = cfg->DPE_Kernel_DpeConfig.DVGF_DRAM_STA;
  ptr[798] = cfg->DPE_Kernel_DpeConfig.DVGF_DRAM_PITCH;
  ptr[799] = cfg->DPE_Kernel_DpeConfig.DVGF_DRAM_SEC_0;
  ptr[800] = cfg->DPE_Kernel_DpeConfig.DVGF_DRAM_SEC_1;
  ptr[804] = cfg->DPE_Kernel_DpeConfig.DVGF_CTRL_STATUS_32b_00;
  ptr[805] = cfg->DPE_Kernel_DpeConfig.DVGF_CTRL_STATUS_32b_01;
  ptr[806] = cfg->DPE_Kernel_DpeConfig.DVGF_CTRL_STATUS_32b_02;
  ptr[807] = cfg->DPE_Kernel_DpeConfig.DVGF_CTRL_STATUS_32b_03;
  ptr[808] = cfg->DPE_Kernel_DpeConfig.DVGF_CTRL_STATUS_32b_04;
  ptr[830] = cfg->DPE_Kernel_DpeConfig.DVGF_CTRL_RESERVED;
  ptr[831] = cfg->DPE_Kernel_DpeConfig.DVGF_CTRL_ATPG;
  ptr[844] = cfg->DPE_Kernel_DpeConfig.DVGF_SRC_00;
  ptr[845] = cfg->DPE_Kernel_DpeConfig.DVGF_SRC_01;
  ptr[846] = cfg->DPE_Kernel_DpeConfig.DVGF_SRC_02;
  ptr[848] = cfg->DPE_Kernel_DpeConfig.DVGF_SRC_04;
  ptr[849] = cfg->DPE_Kernel_DpeConfig.DVGF_SRC_05;
  ptr[850] = cfg->DPE_Kernel_DpeConfig.DVGF_SRC_06;
  ptr[851] = cfg->DPE_Kernel_DpeConfig.DVGF_SRC_07;
  ptr[852] = cfg->DPE_Kernel_DpeConfig.DVGF_SRC_08;
  ptr[853] = cfg->DPE_Kernel_DpeConfig.DVGF_SRC_09;
  ptr[854] = cfg->DPE_Kernel_DpeConfig.DVGF_SRC_10;
  ptr[855] = cfg->DPE_Kernel_DpeConfig.DVGF_SRC_11;
  ptr[856] = cfg->DPE_Kernel_DpeConfig.DVGF_SRC_12;
  ptr[857] = cfg->DPE_Kernel_DpeConfig.DVGF_SRC_13;
  ptr[858] = cfg->DPE_Kernel_DpeConfig.DVGF_SRC_14;
  ptr[859] = cfg->DPE_Kernel_DpeConfig.DVGF_SRC_15;
  ptr[860] = cfg->DPE_Kernel_DpeConfig.DVGF_SRC_16;
  ptr[861] = cfg->DPE_Kernel_DpeConfig.DVGF_SRC_17;
  ptr[862] = cfg->DPE_Kernel_DpeConfig.DVGF_SRC_18;
  ptr[863] = cfg->DPE_Kernel_DpeConfig.DVGF_SRC_19;
  ptr[864] = cfg->DPE_Kernel_DpeConfig.DVGF_SRC_20;
  ptr[865] = cfg->DPE_Kernel_DpeConfig.DVGF_SRC_21;
  ptr[866] = cfg->DPE_Kernel_DpeConfig.DVGF_SRC_22;
  ptr[867] = cfg->DPE_Kernel_DpeConfig.DVGF_SRC_23;
  ptr[868] = cfg->DPE_Kernel_DpeConfig.DVGF_SRC_24;
  ptr[896] = cfg->DPE_Kernel_DpeConfig.DVGF_CORE_00;
  ptr[897] = cfg->DPE_Kernel_DpeConfig.DVGF_CORE_01;
  ptr[898] = cfg->DPE_Kernel_DpeConfig.DVGF_CORE_02;
  ptr[899] = cfg->DPE_Kernel_DpeConfig.DVGF_CORE_03;
  ptr[901] = cfg->DPE_Kernel_DpeConfig.DVGF_CORE_05;
  ptr[902] = cfg->DPE_Kernel_DpeConfig.DVGF_CORE_06;
  ptr[903] = cfg->DPE_Kernel_DpeConfig.DVGF_CORE_07;
  ptr[904] = cfg->DPE_Kernel_DpeConfig.DVGF_CORE_08;
  ptr[905] = cfg->DPE_Kernel_DpeConfig.DVGF_CORE_09;
  ptr[906] = cfg->DPE_Kernel_DpeConfig.DVGF_CORE_10;
  ptr[907] = cfg->DPE_Kernel_DpeConfig.DVGF_CORE_11;
  ptr[908] = cfg->DPE_Kernel_DpeConfig.DVGF_CORE_12;
  ptr[909] = cfg->DPE_Kernel_DpeConfig.DVGF_CORE_13;
  ptr[910] = cfg->DPE_Kernel_DpeConfig.DVGF_CORE_14;
  ptr[911] = cfg->DPE_Kernel_DpeConfig.DVGF_CORE_15;

    // LOG_INF(" DPE pCtrlMeta->common.nddfn(%s) !!",
    //         DPE_File_Path);
    strncpy(file_name, ctrl_meta->nddfp , strlen(ctrl_meta->nddfp));
    strncat(file_name, DPE_name, strlen(DPE_name));


    LOG_INF("1 file_name(%s)", file_name);
    if ((fptr = fopen(file_name, "wb+")) == NULL) {
      DPE_return = 0;
      LOG_INF("fopen fail !!");
    } else {
      if ((fwrite(reinterpret_cast<void*>(ptr), 1, 3648, fptr) < 2)) {
        LOG_INF("fwrite fail !!");
        DPE_return = 0;
      }
      if (fclose(fptr) != 0) {
        DPE_return = 0;
        LOG_INF("fclose fail !!");
      }
    }

  free(ptr);
  LOG_INF("- X.");
  return DPE_return;
}


MVOID DPEV4L2Stream::DequeThread::processParam(DPEParamV4L2& param) {
  MBOOL bRet = MTRUE;
  int DPE_dump_temp = 0;
  // int *Reg_dump;
  // int  Reg_dump2;


  struct pollfd pollFd = {
      .fd = mVideoFd, .events = POLLIN,
  };
  {
    const auto* pRequest =
      reinterpret_cast<DPE_Request*>(param.mV4L2Buf.m.userptr);
    if (g_DPEumpEnable == 1) {
      LOG_INF("DequeThread userptr(%p)\n"
               "userptr->m_ReqNum addr(%llx) value(%u)\n"
               "userptr->m_pDpeConfig addr(%llx)\n"
               "userptr->m_pDpeConfig->Dpe_engineSelect addr(%llx) value(%u)\n",
               pRequest,
               (uint64_t) & pRequest->m_ReqNum, pRequest->m_ReqNum,
               (uint64_t) & pRequest->m_pDpeConfig,
               (uint64_t) & pRequest->m_pDpeConfig->Dpe_engineSelect,
               pRequest->m_pDpeConfig->Dpe_engineSelect);
    }
  }
  {
    if (g_DPEumpEnable == 1) {
      LOG_INF("DPENode::POLLING\n");
    }
    bRet &= poll(&pollFd, m_nfds, EGN_INT_WAIT_TIMEOUT_MS);
    //  LOG_INF("POLL =%d\n", bRet);
  }
  //  LOG_INF("POLL =%d\n", bRet);
  if (bRet <= 0) {
    LOG_INF("v4l2 poll() error : %d, %s", errno, strerror(errno));
    LOG_INF("poll(): events=%d, timeout=%d", pollFd.revents,
            EGN_INT_WAIT_TIMEOUT_MS);
    // ::sem_post(&mEnque);
  } else {
    if (g_DPEumpEnable == 1) {
      LOG_INF("DPENode::EGNDeque");
    }
  const auto* pRequest3 =
      reinterpret_cast<DPE_Request*>(param.mV4L2Buf.m.userptr);
  if (g_DPEumpEnable == 1) {
    LOG_INF("processParam g_DPEumpEnable =%x", g_DPEumpEnable);
  }
  pRequest3->m_pDpeConfig->Dpe_RegDump = g_DPEumpEnable;
  //  LOG_INF("Deque GOGO");
    if (-1 == ioctl(this->mVideoFd, VIDIOC_DQBUF, &(param.mV4L2Buf))) {
      LOG_INF("VIDIOC failed(%d), %s", errno, strerror(errno));
    }
      LOG_INF("DPE engine deque success");
    // ::sem_post(&mEnque);
  }

  const auto* pRequest2 =
      reinterpret_cast<DPE_Request*>(param.mV4L2Buf.m.userptr);
  if (g_DPEumpEnable == 1) {
    LOG_INF(" param.ctrl_meta.nddfp(%s) !!",  param.ctrl_meta.nddfp);
  }

  if (param.ctrl_meta.needDump) {
    DPE_dump_temp =
      DPE_Kernel_DumpReg(pRequest2->m_pDpeConfig, (&param.ctrl_meta));
    if (DPE_dump_temp == 0) {
       LOG_INF("Dump fail");
    }

    // DPE_Kernel_DumpReg_2(pRequest2->m_pDpeConfig.DPE_Kernel_DpeConfig);
    // LOG_INF("RegisterDump 1=%x", RegisterDump[0]);

    /*for (i=0; i<3 ;i++){
      RegisterDump[i] = ((intptr_t)(void *) pRequest2->m_pDpeConfig +i);
      LOG_INF("RegisterDump[i] =%x",RegisterDump[i]);
      LOG_INF("pRequest2->m_pDpeConfig +i 2=%x",
      ((intptr_t)(void *)(pRequest2->m_pDpeConfig +i)));
    }*/
  }



    // LOG_INF("dpe mpfnCallback =%x ,request_FN =%d\n",
    // param.mpfnCallback, param.request_FN);

  if (param.mpfnCallback) {
    param.mpfnCallback(param);
    // if (g_DPEumpEnable == 1) {
      LOG_INF("dpe mpfnCallback OK, request_FN =%d\n",
      param.request_FN);
    // }
  } else {
    LOG_INF("dpe Callback function Missed, request_FN =%d\n",
    param.request_FN);
  }
}

void DPEV4L2Stream::DequeThread::join() {
  this->mThread.join();
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

