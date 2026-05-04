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

/**
    this module support only CAM + DIP only.
    other module like FDVT CAMSV UNI... etc. need to re-pack its owner module
   via inheriting this module
*/
#ifndef HW_AIE_3_0_HARDWARE_FDVT_DRV_H_
#define HW_AIE_3_0_HARDWARE_FDVT_DRV_H_

#include <condition_variable>
#include <mutex>

#include <vector>
#include "../../../../hw/aie/3.0/hardware/camera_fdvt.h"
#include "../fdvtcommon.h"
#include "./engine_drv.h"
#include "./fd_dram_size.h"

using NSCam::NSIoPipe::eENGINE_MAX;
using NSCam::NSIoPipe::eFDVT;
using NSCam::NSIoPipe::EGNInitInfo;
using NSCam::NSIoPipe::FDVTConfig;

/**************************************************************************/
/*                      D E F I N E S / M A C R O S                       */
/**************************************************************************/
//////////////////////////////////////////////////////////////////////////////////////////////

/**
    kernel device name
*/
#define FDVT_DRV_DEV_NAME "/dev/camera-fdvt"

typedef unsigned int MUINT32;
typedef uint16_t MUINT16;
typedef int16_t MINT16;
typedef unsigned char MUINT8;

typedef intptr_t MINTPTR;
typedef uintptr_t MUINTPTR;

/**
    Register R/W IO ctrl
*/
typedef enum {
  FDVT_DRV_RW_IOCTL = 0,  // RW register via IOCTRL
  FDVT_DRV_RW_MMAP = 1,   // RW register via MMAP
  FDVT_DRV_R_ONLY = 2,    // R only
} FDVT_DRV_RW_MODE;

/**
    R/W register structure
*/
typedef struct {
  MUINT32 module;
  MUINT32 Addr;
  MUINT32 Data;
} FDVT_DRV_REG_IO_STRUCT;

/*
 * Engine Customization Control
 */
const ENGINE_CTRL fdvt_ctl[eENGINE_MAX] = {{
    .id = eFDVT,
    .cmd = ECmd_ENQUE_FEEDBACK,
    .int_st = FDVT_INT_ST,
}};

/**************************************************************************/
/*                   C L A S S    D E C L A R A T I O N                   */
/**************************************************************************/
/**
    default accessible module: FDVT only
*/
class FdvtDrvImp : public EngineDrv<FDVTConfig> {
 public:
  ~FdvtDrvImp(void) {}
  FdvtDrvImp(void);

 public:
  static EngineDrv<FDVTConfig>* getInstance();
  virtual void destroyInstance(void) {}

  virtual MBOOL init(EGNInitInfo& InitInfo, const char* userName = "");
  virtual MBOOL uninit(const char* userName = "");

  virtual MBOOL waitIrq(void);

  virtual MBOOL waitFrameDone(MINT32 timeoutMs);
  virtual MBOOL enque(std::vector<FDVTConfig>& ConfigVec);

  virtual MBOOL deque(std::vector<FDVTConfig>& ConfigVec,
                      NSCam::NSIoPipe::FD_RESULT *pFDOUTPUT,
                      NSCam::NSIoPipe::ATTRIBUTE_RESULT *pATTRIBUTEOUTPUT,
                      NSCam::NSIoPipe::POSE_RESULT *pPOSEOUTPUT,
                      NSCam::NSIoPipe::FLD_RESULT *pFLDOUTPUT,
                      unsigned char *pFLDRAWOUT);

 public:
  static MINT32 m_Fd;
  static FDVT_DRV_RW_MODE m_regRWMode;

 private:
  static volatile MINT32 m_UserCnt;
  static MUINT32* m_pFdvtHwRegAddr;

  static std::mutex m_FdvtInitMutex;
  mutable std::mutex FdvtRegMutex;

  // for dbg convenience,dump current user when uninit()
  static char m_UserName[MAX_USER_NUMBER]
                        [MAX_USERS_NAME_SIZE];  // support max user number:
                                               // MAX_USER_NUMBER.
};

#endif  // HW_AIE_3_0_HARDWARE_FDVT_DRV_H_
