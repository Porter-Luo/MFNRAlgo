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






#include "../../../../hw/dpe/isp7s/hardware/dpe_drv.h"


#define LOG_INF(fmt, arg...)        ALOGI(fmt, ##arg);
using std::make_shared;


// CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH_DPE);

// TODO(MTK) : device name - need to discuss with drv team
#define EGN_INT_WAIT_TIMEOUT_MS (1000)  // Early Poting is slow.

#define DPE_DEV_NAME "dpe"
#define DEV_VIDEO_MAX_COUNT 256
#define MAX_PATH_SIZE 255
#define DPE_BASE_HW 0x1B210000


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
char DPE_File_Path[512];
// char DPE_DVS_File_Path[512];
// char DPE_DVP_File_Path[512];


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
AOSP_BUF_INFO Imem_Buffer_Out_OCC;
AOSP_BUF_INFO Imem_Buffer_Out_OCC_EXT;
AOSP_BUF_INFO Imem_Buffer_Dvp_Y;
AOSP_BUF_INFO Imem_Buffer_Dvp_C;
AOSP_BUF_INFO Imem_Buffer_Out_CRM;
AOSP_BUF_INFO Imem_Buffer_Out_ASF_RD;
AOSP_BUF_INFO Imem_Buffer_Out_ASF_RD_EXT;
AOSP_BUF_INFO Imem_Buffer_Out_ASF_HF;
AOSP_BUF_INFO Imem_Buffer_Out_ASF_HF_EXT;
AOSP_BUF_INFO Imem_Buffer_Out_WMF_FILT;
AOSP_BUF_INFO Imem_Buffer_P4_Src_L_Pre;
AOSP_BUF_INFO Imem_Buffer_P4_Src_R_Pre;
AOSP_BUF_INFO Imem_Buffer_P4_L_DV;
AOSP_BUF_INFO Imem_Buffer_P4_R_DV;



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
#define DVS_SRC_13_L_VMAP0_HW        (DPE_BASE_HW + 0x134)
#define DVS_SRC_14_L_VMAP1_HW        (DPE_BASE_HW + 0x138)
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
#define DVS_OCC_PQ_0_HW              (DPE_BASE_HW + 0x3A0)
#define DVS_OCC_PQ_1_HW              (DPE_BASE_HW + 0x3A4)
#define DVS_OCC_PQ_2_HW              (DPE_BASE_HW + 0x3A8)
#define DVS_OCC_PQ_3_HW              (DPE_BASE_HW + 0x3AC)
#define DVS_OCC_PQ_4_HW              (DPE_BASE_HW + 0x3B0)
#define DVS_OCC_PQ_5_HW              (DPE_BASE_HW + 0x3B4)
#define DVS_OCC_PQ_6_HW              (DPE_BASE_HW + 0x3B8)
#define DVS_OCC_PQ_7_HW              (DPE_BASE_HW + 0x3BC)
#define DVS_OCC_PQ_8_HW              (DPE_BASE_HW + 0x3C0)
#define DVS_OCC_PQ_9_HW              (DPE_BASE_HW + 0x3C4)
#define DVS_OCC_PQ_10_HW             (DPE_BASE_HW + 0x3C8)
#define DVS_OCC_PQ_11_HW             (DPE_BASE_HW + 0x3CC)
#define DVS_OCC_ATPG_HW              (DPE_BASE_HW + 0x3D0)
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
  LOG_INF("DPEV4L2Stream::init");
  MBOOL bRet = MTRUE;
  // open device
  // if((mVideoFd = open_device("dev/video10", 0)) >= 0)
  if (-1 != v4l2_find_video_open_dev()) {
    g_DPEumpEnable = property_get_int32("vendor.camera.dpe.dumpreg.en", 0);
    gDPENDDdump_En = MFALSE;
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
  mInitState = bRet;
  return bRet;
}

MBOOL DPEV4L2Stream::uninit() {
  LOG_INF("uninit +");
  if (mDequeThread != NULL) {
    mDequeThread->signalStop();
    mDequeThread->join();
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
  LOG_INF("uninit -");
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

  int nddret = MFALSE;
  // char a[512] = "test.reg";
  // unsigned int dmabuf_fd;
  // unsigned int buffer_size = 100;


  NSCam::TuningUtils::INdd* ndd = NSCam::TuningUtils::INdd::getInstance();

  if (ndd && ndd->is_enable_ndd()) {
    LOG_INF("Star Ndd dump nddret:%d ,catregory(%d)",
            nddret, enqueData.ctrl_meta.category);
    nddret = IsNddDump(enqueData, ndd, enqueData.ctrl_meta.category,
                      enqueData.ctrl_meta.nddData);

    gDPENDDdump_En = nddret;

    memcpy(DPE_File_Path, enqueData.ctrl_meta.nddfp, 512);

     LOG_INF("gDPENDDdump_En:%d ,nddret:%d, pCtrlMeta->common.nddfn(%s)"
            "DPE_FP (%s), catregory(%d)!!",
          gDPENDDdump_En, nddret, enqueData.ctrl_meta.nddfp, DPE_File_Path ,
          enqueData.ctrl_meta.category);
  }

  // memcpy(enqueData.ctrl_meta.nddfp,a ,512);
  // LOG_INF("enqueData.ctrl_meta.nddfp(%s) !!",
             // enqueData.ctrl_meta.nddfp);

  LOG_INF("DPENode::EGNenque");

  if (enqueData.mDpeConfig.Dpe_engineSelect == 1) {
    DVS_P4_EN =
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
      LOG_INF("Imem_Buffer_Src_L VA: %lx , FD: %d , Ofs: %d\n",
      enqueData.mDpeConfig.Dpe_InBuf_SrcImg_Y_L,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_L_fd,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_L_Ofs);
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
      LOG_INF("Imem_Buffer_Src_R VA: %x , FD: %d , Ofs: %d\n",
      enqueData.mDpeConfig.Dpe_InBuf_SrcImg_Y_R,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_R_fd,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_R_Ofs);
    }
    //  -----------------------------------------dpe_vmapInDram_l_000
    Imem_Buffer_VMap_L.virtAddr = reinterpret_cast<void*> \
    (enqueData.ConfigBuffer.Dpe_InBuf_ValidMap_L->getBufVA(0));
    enqueData.mDpeConfig.Dpe_InBuf_ValidMap_L =
    (intptr_t)reinterpret_cast<void*>(Imem_Buffer_VMap_L.virtAddr);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_ValidMap_L_fd = \
    enqueData.ConfigBuffer.Dpe_InBuf_ValidMap_L->getPlaneFD(0);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_ValidMap_L_Ofs = \
    enqueData.ConfigBuffer.Dpe_InBuf_ValidMap_L->getPlaneOffsetInBytes(0);
    if (g_DPEumpEnable == 1) {
      LOG_INF("Imem_Buffer_VMap_L VA: %x , FD: %d , Ofs: %d\n",
      enqueData.mDpeConfig.Dpe_InBuf_ValidMap_L,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_ValidMap_L_fd,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_ValidMap_L_Ofs);
    }
    //  -----------------------------------------dpe_vmapInDram_r_000
    Imem_Buffer_VMap_R.virtAddr = reinterpret_cast<void*> \
    (enqueData.ConfigBuffer.Dpe_InBuf_ValidMap_R->getBufVA(0));
    enqueData.mDpeConfig.Dpe_InBuf_ValidMap_R =
    (intptr_t)reinterpret_cast<void*>(Imem_Buffer_VMap_R.virtAddr);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_ValidMap_R_fd = \
    enqueData.ConfigBuffer.Dpe_InBuf_ValidMap_R->getPlaneFD(0);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_ValidMap_R_Ofs = \
    enqueData.ConfigBuffer.Dpe_InBuf_ValidMap_R->getPlaneOffsetInBytes(0);
    if (g_DPEumpEnable == 1) {
      LOG_INF("Imem_Buffer_VMap_R VA: %x , FD: %d , Ofs: %d\n",
      enqueData.mDpeConfig.Dpe_InBuf_ValidMap_R,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_ValidMap_R_fd,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_ValidMap_R_Ofs);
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
      LOG_INF("Imem_Buffer_Out_OCC VA: %x , FD: %d , Ofs: %d\n",
      enqueData.mDpeConfig.Dpe_OutBuf_OCC,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_OCC_fd,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_OCC_Ofs);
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
    LOG_INF("Imem_Buffer_Out_OCC_EXT VA: %x , FD: %d, Ofs: %d\n",
      enqueData.mDpeConfig.Dpe_OutBuf_OCC_Ext,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_OCC_Ext_fd,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_OCC_Ext_Ofs);


      LOG_INF("DVS_ME_28 VA: 0x%lx \n",
      enqueData.mDpeConfig.Dpe_DVSSettings.TuningBuf_ME.DVS_ME_28);
    }
    if (DVS_P4_EN == 1) {
      if (g_DPEumpEnable == 1) {
        LOG_INF("P4 Enable \n");
      }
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
        LOG_INF("Imem_Buffer_P4_Src_L_Pre VA: %x , FD: %d, Ofs: %d\n",
        enqueData.mDpeConfig.Dpe_InBuf_SrcImg_Y_L_Pre,
        enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_L_Pre_fd,
        enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_L_Pre_Ofs);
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
         LOG_INF("Imem_Buffer_P4_Src_R_Pre VA: %x , FD: %d, Ofs: %d\n",
         enqueData.mDpeConfig.Dpe_InBuf_SrcImg_Y_R_Pre,
         enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_R_Pre_fd,
         enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_R_Pre_Ofs);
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
         LOG_INF("Dpe_InBuf_P4_L_DV VA: %x , FD: %d , Ofs: %d\n",
         enqueData.mDpeConfig.Dpe_InBuf_P4_L_DV,
         enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_P4_L_DV_fd,
         enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_P4_L_DV_Ofs);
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
         LOG_INF("Dpe_InBuf_P4_R_DV VA: %x , FD: %d, Ofs: %d\n",
         enqueData.mDpeConfig.Dpe_InBuf_P4_R_DV,
         enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_P4_R_DV_fd,
         enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_P4_R_DV_Ofs);
       }
    }
  }

  if (enqueData.mDpeConfig.Dpe_engineSelect == 2) {
    OCC_Size = CAL_ALIGN128(occ_w) * eng_base_h;
    CRM_Size = CAL_ALIGN128(occ_w*2) * eng_base_h;

    //  ------------------------------------------DVP_pxInDram_Y
    Imem_Buffer_Dvp_Y.virtAddr = reinterpret_cast<void*> \
    (enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_Y->getBufVA(0));
    enqueData.mDpeConfig.Dpe_InBuf_SrcImg_Y =
    (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Dvp_Y.virtAddr);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_fd =
    enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_Y->getPlaneFD(0);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_Ofs =
    enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_Y->getPlaneOffsetInBytes(0);
    if (g_DPEumpEnable == 1) {
      LOG_INF("Imem_Buffer_Dvp_Y VA: %x , FD: %d , Ofs: %d\n",
      enqueData.mDpeConfig.Dpe_InBuf_SrcImg_Y,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_fd,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_Y_Ofs);
    }
    //  ------------------------------------------DVP_pxInDram_C
    Imem_Buffer_Dvp_C.virtAddr = reinterpret_cast<void*> \
    (enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_C->getBufVA(0));
    enqueData.mDpeConfig.Dpe_InBuf_SrcImg_C =
    (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Dvp_C.virtAddr);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_C_fd =
    enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_C->getPlaneFD(0);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_InBuf_SrcImg_C_Ofs =
    enqueData.ConfigBuffer.Dpe_InBuf_SrcImg_C->getPlaneOffsetInBytes(0);
    if (g_DPEumpEnable == 1) {
      LOG_INF("Imem_Buffer_Dvp_C VA: %x , FD: %d, Ofs: %d\n",
      enqueData.mDpeConfig.Dpe_InBuf_SrcImg_C,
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
      LOG_INF("Imem_Buffer_Out_OCC VA: %x , FD: %d, Ofs: %d\n",
      enqueData.mDpeConfig.Dpe_InBuf_OCC,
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
      LOG_INF("Imem_Buffer_Out_CRM VA: %x , FD: %d, Ofs: %d\n",
      enqueData.mDpeConfig.Dpe_OutBuf_CRM,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_CRM_fd,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_CRM_Ofs);
    }
    //  ------------------------------------------DVP_asf_rd_outDram
    Imem_Buffer_Out_ASF_RD.virtAddr = reinterpret_cast<void*> \
    (enqueData.ConfigBuffer.Dpe_OutBuf_ASF_RD->getBufVA(0));
    enqueData.mDpeConfig.Dpe_OutBuf_ASF_RD =
    (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Out_ASF_RD.virtAddr);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_RD_fd =
    enqueData.ConfigBuffer.Dpe_OutBuf_ASF_RD->getPlaneFD(0);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_RD_Ofs =
    enqueData.ConfigBuffer.Dpe_OutBuf_ASF_RD->getPlaneOffsetInBytes(0);
    if (g_DPEumpEnable == 1) {
      LOG_INF("Imem_Buffer_Out_ASF_RD VA: %x , FD: %d, Ofs: %d\n",
      enqueData.mDpeConfig.Dpe_OutBuf_ASF_RD,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_RD_fd,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_RD_Ofs);
    }
    //  ------------------------------------------DVP_asf_hf_outDram
    Imem_Buffer_Out_ASF_HF.virtAddr = reinterpret_cast<void*> \
    (enqueData.ConfigBuffer.Dpe_OutBuf_ASF_HF->getBufVA(0));
    enqueData.mDpeConfig.Dpe_OutBuf_ASF_HF =
    (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Out_ASF_HF.virtAddr);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_HF_fd =
    enqueData.ConfigBuffer.Dpe_OutBuf_ASF_HF->getPlaneFD(0);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_HF_Ofs =
    enqueData.ConfigBuffer.Dpe_OutBuf_ASF_HF->getPlaneOffsetInBytes(0);
    if (g_DPEumpEnable == 1) {
      LOG_INF("Imem_Buffer_Out_ASF_RD VA: %x , FD: %d, Ofs: %d\n",
      enqueData.mDpeConfig.Dpe_OutBuf_ASF_HF,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_HF_fd,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_ASF_HF_Ofs);
    }
    /*------------------------------------------DVP_wmf_filt_outDram*/
    Imem_Buffer_Out_WMF_FILT.virtAddr = reinterpret_cast<void*> \
    (enqueData.ConfigBuffer.Dpe_OutBuf_WMF_FILT->getBufVA(0));
    enqueData.mDpeConfig.Dpe_OutBuf_WMF_FILT =
    (intptr_t)reinterpret_cast<void*>(Imem_Buffer_Out_WMF_FILT.virtAddr);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_WMF_FILT_fd =
    enqueData.ConfigBuffer.Dpe_OutBuf_WMF_FILT->getPlaneFD(0);
    enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_WMF_FILT_Ofs =
    enqueData.ConfigBuffer.Dpe_OutBuf_WMF_FILT->getPlaneOffsetInBytes(0);
    if (g_DPEumpEnable == 1) {
      LOG_INF("Imem_Buffer_Out_WMF_FILT VA: %x , FD: %d, Ofs: %d\n",
      enqueData.mDpeConfig.Dpe_OutBuf_WMF_FILT,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_WMF_FILT_fd,
      enqueData.mDpeConfig.DPE_DMapSettings.Dpe_OutBuf_WMF_FILT_Ofs);
    }
  }

  if (g_DPEumpEnable == 1) {
    LOG_INF("enqueData g_DPEumpEnable =%x", g_DPEumpEnable);
  }
  if ((gDPENDDdump_En == 1) || (g_DPEumpEnable == 1))
    enqueData.mDpeConfig.Dpe_RegDump = 1;
  else
    enqueData.mDpeConfig.Dpe_RegDump = 0;

  if (g_DPEumpEnable == 1) {
    LOG_INF("enqueData test Dpe_RegDump =%x", enqueData.mDpeConfig.Dpe_RegDump);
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
  return bRet;
}

MVOID DPEV4L2Stream::destroyInstance() {
  delete this;
}

/*******************************************************************************
 * DequeThread
 ********************************************************************************/

DPEV4L2Stream::DequeThread::DequeThread(int videoFd)
    : mVideoFd(videoFd), mStop(MFALSE), m_nfds(1) {}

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


bool DPEV4L2Stream::DequeThread::DPE_Kernel_DumpReg(struct DPE_Config * cfg ) {
  char file_name[512] = "\0";
  char* DPE_name = "dpe.reg";
  // char* DVS_name = "DVS_reg.reg";
  // char* DVP_name = "DVP_reg.reg";
  FILE* fptr = NULL;
  // struct ctrl_meta_t *ctrl_meta = NULL;

  unsigned int * ptr = NULL;
  unsigned int DPE_return = 1;

  ptr = (unsigned int *) malloc(sizeof(unsigned int) * 800);

  if (ptr == NULL) {
    return 0;
  }

  // ctrl_meta =(struct ctrl_meta_t *)ctrlmeta_va;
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

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_CUR_STATUS_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_CUR_STATUS);
  ptr[28] = cfg->DPE_Kernel_DpeConfig.DVS_CUR_STATUS;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_CTRL_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_SRC_CTRL);
  ptr[29] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_CTRL;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_CRC_CTRL_HW),
          cfg->DPE_Kernel_DpeConfig.DVS_CRC_CTRL);
  ptr[32] = cfg->DPE_Kernel_DpeConfig.DVS_CRC_CTRL;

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
  ptr[75] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_10_R_FRM1;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_12_R_FRM3_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_SRC_12_R_FRM3);
  ptr[76] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_12_R_FRM3;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_13_L_VMAP0_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_SRC_13_L_VMAP0);
  ptr[77] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_13_L_VMAP0;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_14_L_VMAP1_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_SRC_14_L_VMAP1);
  ptr[78] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_14_L_VMAP1;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_15_L_VMAP2_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_SRC_15_L_VMAP2);
  ptr[79] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_15_L_VMAP2;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_16_L_VMAP3_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_SRC_16_L_VMAP3);
  ptr[80] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_16_L_VMAP3;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_17_R_VMAP0_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_SRC_17_R_VMAP0);
  ptr[81] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_17_R_VMAP0;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_18_R_VMAP1_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_SRC_18_R_VMAP1);
  ptr[82] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_18_R_VMAP1;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_19_R_VMAP2_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_SRC_19_R_VMAP2);
  ptr[83] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_19_R_VMAP2;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_20_R_VMAP3_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_SRC_20_R_VMAP3);
  ptr[84] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_20_R_VMAP3;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_21_P4_L_DV_ADR_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_SRC_21_P4_L_DV_ADR);
  ptr[85] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_21_P4_L_DV_ADR;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_26_OCCDV0_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_SRC_26_OCCDV0);
  ptr[90] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_26_OCCDV0;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_27_OCCDV1_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_SRC_27_OCCDV1);
  ptr[91] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_27_OCCDV1;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_28_OCCDV2_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_SRC_28_OCCDV2);
  ptr[92] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_28_OCCDV2;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_29_OCCDV3_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_SRC_29_OCCDV3);
  ptr[93] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_29_OCCDV3;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_34_P4_R_DV_ADR_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_SRC_34_P4_R_DV_ADR);
  ptr[98] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_34_P4_R_DV_ADR;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_42_OCCDV_EXT0_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_SRC_42_OCCDV_EXT0);
  ptr[106] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_42_OCCDV_EXT0;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_43_OCCDV_EXT1_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_SRC_43_OCCDV_EXT1);
  ptr[107] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_43_OCCDV_EXT1;

  // LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_44_OCCDV_EXT2_HW),
    // cfg->DPE_Kernel_DpeConfig.DVS_SRC_44_OCCDV_EXT2);
  ptr[108] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_44_OCCDV_EXT2;

  // LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_45_OCCDV_EXT3_HW),
    // cfg->DPE_Kernel_DpeConfig.DVS_SRC_45_OCCDV_EXT3);
  ptr[109] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_45_OCCDV_EXT3;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_SRC_46_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_SRC_46);
  ptr[110] = cfg->DPE_Kernel_DpeConfig.DVS_SRC_46;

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

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_DRAM_SEC_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_DRAM_SEC);
  ptr[116] = cfg->DPE_Kernel_DpeConfig.DVS_DRAM_SEC;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_CTRL_RESERVED_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_CTRL_RESERVED);
  ptr[190] = cfg->DPE_Kernel_DpeConfig.DVS_CTRL_RESERVED;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_CTRL_ATPG_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_CTRL_ATPG);
  ptr[191] = cfg->DPE_Kernel_DpeConfig.DVS_CTRL_RESERVED;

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

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_PQ_0_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_0);
  ptr[232] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_0;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_PQ_1_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_1);
  ptr[233] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_1;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_PQ_2_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_2);
  ptr[234] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_2;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_PQ_3_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_3);
  ptr[235] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_3;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_PQ_4_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_4);
  ptr[236] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_4;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_PQ_5_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_5);
  ptr[237] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_5;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_PQ_6_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_6);
  ptr[238] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_6;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_PQ_7_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_7);
  ptr[239] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_7;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_PQ_8_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_8);
  ptr[240] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_8;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_PQ_9_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_9);
  ptr[241] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_9;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_PQ_10_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_10);
  ptr[242] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_10;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_PQ_11_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_11);
  ptr[243] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_PQ_11;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVS_OCC_ATPG_HW),
    cfg->DPE_Kernel_DpeConfig.DVS_OCC_ATPG);
  ptr[244] = cfg->DPE_Kernel_DpeConfig.DVS_OCC_ATPG;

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

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_CTRL_STATUS2_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_CTRL_STATUS2);
  ptr[534] = cfg->DPE_Kernel_DpeConfig.DVP_CTRL_STATUS2;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_IRQ_STATUS_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_IRQ_STATUS);
  ptr[535] = cfg->DPE_Kernel_DpeConfig.DVP_IRQ_STATUS;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_FRM_STATUS0_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_FRM_STATUS0);
  ptr[536] = cfg->DPE_Kernel_DpeConfig.DVP_FRM_STATUS0;

  LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_FRM_STATUS2_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_FRM_STATUS2);
  ptr[538] = cfg->DPE_Kernel_DpeConfig.DVP_FRM_STATUS2;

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

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_24_WMF_HFDV_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_24_WMF_HFDV);*/
  ptr[568] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_24_WMF_HFDV;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_25_WMF_DV0_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_25_WMF_DV0);*/
  ptr[569] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_25_WMF_DV0;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_26_WMF_DV1_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_26_WMF_DV1);*/
  ptr[570] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_26_WMF_DV1;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_27_WMF_DV2_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_27_WMF_DV2);*/
  ptr[571] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_27_WMF_DV2;

  /*LOG_INF("[0x%08X %08X]\n", (unsigned int)(DVP_SRC_28_WMF_DV3_HW),
    cfg->DPE_Kernel_DpeConfig.DVP_SRC_28_WMF_DV3);*/
  ptr[572] = cfg->DPE_Kernel_DpeConfig.DVP_SRC_28_WMF_DV3;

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

  if (gDPENDDdump_En == 1) {
    // LOG_INF(" DPE pCtrlMeta->common.nddfn(%s) !!",
    //         DPE_File_Path);
    strncpy(file_name, DPE_File_Path , strlen(DPE_File_Path));
    strncat(file_name, DPE_name, strlen(DPE_name));

    // strncpy(file_name, DPE_ctrl_meta.ctrl_meta.nddfp ,
    // strlen(DPE_ctrl_meta.ctrl_meta.nddfp));
    // strncpy(file_name, "/data/debuglogger/mobilelog/" , 28);
    LOG_INF("1 file_name(%s)", file_name);
    if ((fptr = fopen(file_name, "wb+")) == NULL) {
      DPE_return = 0;
      LOG_INF("fopen fail !!");
    } else {
      if ((fwrite(reinterpret_cast<void*>(ptr), 1, 3072, fptr) < 2)) {
        LOG_INF("fwrite fail !!");
        DPE_return = 0;
      }
      if (fclose(fptr) != 0) {
        DPE_return = 0;
        LOG_INF("fclose fail !!");
      }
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
               "userptr->m_pDpeConfig->Dpe_engineSelect addr(%llx) value(%u)",
               pRequest,
               (uint64_t) & pRequest->m_ReqNum, pRequest->m_ReqNum,
               (uint64_t) & pRequest->m_pDpeConfig,
               (uint64_t) & pRequest->m_pDpeConfig->Dpe_engineSelect,
               pRequest->m_pDpeConfig->Dpe_engineSelect);
    }
  }
  {
    if (g_DPEumpEnable == 1) {
      LOG_INF("DPENode::POLLING");
    }
    bRet &= poll(&pollFd, m_nfds, EGN_INT_WAIT_TIMEOUT_MS);
  }
  if (bRet <= 0) {
    LOG_INF("v4l2 poll() error : %d, %s", errno, strerror(errno));
    LOG_INF("poll(): events=%d, timeout=%d", pollFd.revents,
            EGN_INT_WAIT_TIMEOUT_MS);
  } else {
    LOG_INF("DPENode::EGNDeque");

  const auto* pRequest3 =
      reinterpret_cast<DPE_Request*>(param.mV4L2Buf.m.userptr);
  if (g_DPEumpEnable == 1) {
    LOG_INF("processParam g_DPEumpEnable =%x", g_DPEumpEnable);
  }
  pRequest3->m_pDpeConfig->Dpe_RegDump = g_DPEumpEnable;

    if (-1 == ioctl(this->mVideoFd, VIDIOC_DQBUF, &(param.mV4L2Buf))) {
      LOG_INF("VIDIOC failed(%d), %s", errno, strerror(errno));
    }
    LOG_INF("DPE engine deque success");
  }

  const auto* pRequest2 =
      reinterpret_cast<DPE_Request*>(param.mV4L2Buf.m.userptr);
  if (g_DPEumpEnable == 1) {
    LOG_INF(" param.ctrl_meta.nddfp(%s) !!",  param.ctrl_meta.nddfp);
  }
  if (gDPENDDdump_En == 1) {
    // DPE_Kernel_DumpReg(pRequest2->m_pDpeConfig);
    DPE_dump_temp = DPE_Kernel_DumpReg(pRequest2->m_pDpeConfig);
    if (DPE_dump_temp == 0) {
       LOG_INF("Dump fail");
    }
    gDPENDDdump_En = 0;
    // DPE_Kernel_DumpReg_2(pRequest2->m_pDpeConfig.DPE_Kernel_DpeConfig);
    // LOG_INF("RegisterDump 1=%x", RegisterDump[0]);

    /*for (i=0; i<3 ;i++){
      RegisterDump[i] = ((intptr_t)(void *) pRequest2->m_pDpeConfig +i);
      LOG_INF("RegisterDump[i] =%x",RegisterDump[i]);
      LOG_INF("pRequest2->m_pDpeConfig +i 2=%x",
      ((intptr_t)(void *)(pRequest2->m_pDpeConfig +i)));
    }*/
  }


  if (g_DPEumpEnable == 1) {
    LOG_INF("dpe param.mpfnCallback =%x", param.mpfnCallback);
  }
  if (param.mpfnCallback) {
    param.mpfnCallback(param);
    if (g_DPEumpEnable == 1) {
      LOG_INF("dpe param.mpfnCallback OKOK");
    }
  } else {
    LOG_INF("dpe Callback function Missed");
  }
}

void DPEV4L2Stream::DequeThread::join() {
  this->mThread.join();
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

