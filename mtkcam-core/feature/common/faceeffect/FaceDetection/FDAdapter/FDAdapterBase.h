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

#ifndef FEATURE_COMMON_FACEEFFECT_FACEDETECTION_FDADAPTER_FDADAPTERBASE_H_
#define FEATURE_COMMON_FACEEFFECT_FACEDETECTION_FDADAPTER_FDADAPTERBASE_H_

#include "MTKDetection.h"
#include <memory>

struct PreAttr_param {
  FdOptions* FDOps;
  fd_cal_struct* fd_cal_data;
  bool isSecureFD;
  int* gammaCtrl;
  uint16_t** workbufList;
  int* patchSize;
  int* AIEAttrTask;
};

class FDAdapterBase {
  friend class std::default_delete<FDAdapterBase>;

 public:
  static std::unique_ptr<FDAdapterBase> createInstance();
  virtual void FDVTInit(MTKFDFTInitInfo* FDFTInitInfo) = 0;
  virtual fd_cal_struct* preHW(FdOptions* FDOps) = 0;
  virtual void preAttr(PreAttr_param* param,
               unsigned char todoList[][MAX_CROP_NUM],
               unsigned char bufStatus[][MAX_CROP_NUM]) = 0;
  //
  virtual void FDVTMainROIforHWFLD(uint16_t ROIRIP[][6],
                                   int* nFLD) {}
  virtual void FDVTMainJoinHWFLD(int16_t fldResult[][26],
                                 int16_t nFLD) {}
  virtual void FDVTMainPostPhase() = 0;
  virtual void FDVTMainJoinPhase(unsigned char* bufStatus,
    int16_t gender_FM[][MAX_AIE2_ATT_LEN],
    int idx_attr) = 0;
  virtual void FDVTGetICSResult(MUINT8* fd_result,
                        MUINT8* pbuf,
                        MUINT32 FDhw_W,
                        MUINT32 FDhw_H,
                        int lcm,
                        int sensor,
                        int camera_type,
                        int draw_type) = 0;
  virtual void FDVTReset() = 0;

 protected:
  virtual ~FDAdapterBase() = default;
  MUINT32 mFDW;
  MUINT32 mFDH;
};

#endif  // FEATURE_COMMON_FACEEFFECT_FACEDETECTION_FDADAPTER_FDADAPTERBASE_H_
