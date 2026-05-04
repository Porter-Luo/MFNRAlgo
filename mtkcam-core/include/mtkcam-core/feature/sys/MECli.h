/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2010. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 * PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 * ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 * PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
*AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
*RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
*"AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
*IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
*FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
*ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
*USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
*TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
*MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
*SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
*LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
*MEDIATEK'S OPTION,
*      TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY
*SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
*SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
*WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
*PRINCIPLES.
 ************************************************************************************************/

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_SYS_MECLI_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_SYS_MECLI_H_
#include <chrono>
#include <string>
#include <memory>
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"

using Clock = std::chrono::high_resolution_clock;
using TimePoint = std::chrono::time_point<Clock>;

using mcam::IImageBuffer;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

typedef struct MEResult {
  IImageBuffer *pME_L0 = NULL;
  IImageBuffer *pReserved_1 = NULL;
  IImageBuffer *pReserved_2 = NULL;
  IImageBuffer *pReserved_3 = NULL;
  IImageBuffer *pReserved_4 = NULL;
  IImageBuffer *pReserved_5 = NULL;

  IImageBuffer *pME_MMAP = NULL;
  MSize mME_L0_Size;

  uint64_t timestamp = 0;
  uint32_t frameNo = 0;
  bool valid = false;

  TimePoint tpPush;     // time in ms
  TimePoint tpAcquire;  // time in ms

  void print();
} MEResult;

typedef enum eMENotifyEvt {
  ME_NOTIFY_UNKNOWN = 0,
  ME_NOTIFY_WAIT_FINISH,  // wait for Clients to release all ME bufs
  ME_NOTIFY_UPDATE,       // notify data updated
} eMENotifyEvent;

typedef struct MENotifyEvt {
  eMENotifyEvent eType;
  MUINT32 prevFrameNo = 0;
  MUINT32 currFrameNo = 0;
} MENotifyEvent;

#define MECLI_INVALID_SENSOR_ID (unsigned) (-1)
#define MECLI_INVALID_USER_ID (unsigned) (-1)

class MECli {
 public:
  /** Create MECli instance.
    */
  static std::shared_ptr<MECli> createInstance(
    const char* user,
    uint32_t sensorID,
    const std::function<void(MENotifyEvent evt)>& fpNotify);

  static bool registerME(const std::shared_ptr<MECli>& cli);
  static bool unregisterME(const std::shared_ptr<MECli>& cli);

  virtual MEResult acquire() = 0;
  virtual bool release(const MEResult &res) = 0;

  virtual ~MECli();

  // debug API
  virtual void printMEInfos() = 0;
  virtual bool isMEInfosEmpty() = 0;
  virtual const char* getUserName() = 0;
  virtual uint32_t getSensorID() = 0;
  virtual void printMECliInfo() = 0;

  virtual void notify(MENotifyEvent evt) = 0;

 protected:
  virtual bool doRegister(const std::shared_ptr<MECli>&cli) = 0;
  virtual bool doUnregister(const std::shared_ptr<MECli>&cli) = 0;
};

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_SYS_MECLI_H_

