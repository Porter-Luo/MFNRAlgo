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
#ifndef HW_AIE_3_0_HARDWARE_ENGINE_DRV_H_
#define HW_AIE_3_0_HARDWARE_ENGINE_DRV_H_

#include <vector>
#include "../fdvtcommon.h"

/**************************************************************************/
/*                      D E F I N E S / M A C R O S                       */
/**************************************************************************/
//////////////////////////////////////////////////////////////////////////////////////////////
/**
    max user number supported by this module.
*/
#define MAX_USER_NUMBER 32
#define MAX_USER_NAME_SIZE 32
#define MAX_USERS_NAME_SIZE 48
#define E_ENGINE_MAX 1  // eENGINE_MAX

/******************************************************************************
 *
 * @enum ECmd
 * @brief enum for enqueue/dequeue signal control(from RscStream.h).
 * @details
 *
 ******************************************************************************/
enum ECmd {
  ECmd_UNKNOWN = 0,
  ECmd_ENQUE,
  ECmd_ENQUE_FEEDBACK,
  ECmd_DEQUENEXTCQ,
  ECmd_INIT,
  ECmd_UNINIT
};

/*
 * Engine Control Table
 */
typedef struct {
  /*TODO: use SUB_ENGINE_ID in rsccmmon? */
  MUINT32 id;
  ECmd cmd;
  MUINT32 int_st;
} ENGINE_CTRL;

extern const ENGINE_CTRL fdvt_ctl[1];

/*
 * Engine Error Status
 */
enum { ERR_NULL_TABLE = -1, ERR_INVALID_ENGINE = -2 };

/**************************************************************************/
/*                   C L A S S    D E C L A R A T I O N                   */
/**************************************************************************/
template <class T>
class EngineDrv {
 protected:
  virtual ~EngineDrv() {}

 public:
  static EngineDrv* createInstance();
  virtual void destroyInstance(void) = 0;
  virtual MBOOL init(NSCam::NSIoPipe::EGNInitInfo& szInitInfo,
                     const char* userName = "") = 0;
  virtual MBOOL uninit(const char* userName = "") = 0;
  virtual MBOOL waitFrameDone(MINT32 timeoutMs) = 0;
  /*TODO : argument template for RSCConfig?*/
  virtual MBOOL enque(std::vector<T>& ConfigVec) = 0;
  virtual MBOOL deque(std::vector<T>& ConfigVec,
                      NSCam::NSIoPipe::FD_RESULT *pFDOUTPUT,
                      NSCam::NSIoPipe::ATTRIBUTE_RESULT *pATTRIBUTEOUTPUT,
                      NSCam::NSIoPipe::POSE_RESULT *pPOSEOUTPUT,
                      NSCam::NSIoPipe::FLD_RESULT *pFLDOUTPUT,
                      unsigned char *pFLDRAWOUT) = 0;

  MINT32 queryCmd(MUINT32 engine, ECmd& cmd) {
    if (ctl_fdvt_tbl == NULL) {
      return ERR_NULL_TABLE;
    }

    if (engine >= NSCam::NSIoPipe::eENGINE_MAX) {
      cmd = ECmd_UNKNOWN;
      return ERR_INVALID_ENGINE;
    }

    cmd = ctl_fdvt_tbl[engine].cmd;

    return 0;
  }

  MUINT32 queryInterrupt(MUINT32 engine) {
    if (ctl_fdvt_tbl == NULL) {
      return ERR_NULL_TABLE;
    }

    if (engine >= NSCam::NSIoPipe::eENGINE_MAX) {
      return ERR_INVALID_ENGINE;
    }

    return ctl_fdvt_tbl[engine].int_st;
  }

 protected:
  const ENGINE_CTRL* const ctl_fdvt_tbl = fdvt_ctl;
};

#endif  // HW_AIE_3_0_HARDWARE_ENGINE_DRV_H_
