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
 * MediaTek Inc. (C) 2018. All rights reserved.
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
#ifndef INCLUDE_MTKCAM_CORE_FEATURE_MFNR_IMFLLEXIFINFO_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_MFNR_IMFLLEXIFINFO_H_

#include "IMfllNvram.h"
#include "MfllDefs.h"
#include "MfllTypes.h"

#include <deque>
#include <map>
#include <memory>
#include <string>

namespace mfll {

class IMfllExifInfo {
 public:
  static std::shared_ptr<IMfllExifInfo> createInstance(void);

  /* interfaces */
 public:
  virtual enum MfllErr init() = 0;

  virtual enum MfllErr updateInfo(const MfllCoreDbgInfo_t& dbgInfo) = 0;

  virtual enum MfllErr updateInfo(IMfllNvram* pNvram) = 0;

  virtual enum MfllErr updateInfo(unsigned int key, uint32_t value) = 0;

  virtual uint32_t getInfo(unsigned int key) = 0;

  virtual const std::map<unsigned int, uint32_t>& getInfoMap() = 0;

  virtual enum MfllErr sendCommand(const std::string& cmd,
                                   const std::deque<void*>& dataset) = 0;

  /**
   *  To check MF exif version
   */
  virtual unsigned int getVersion() = 0;

 protected:
  virtual ~IMfllExifInfo() {}
};
}; /* namespace mfll */

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_MFNR_IMFLLEXIFINFO_H_

