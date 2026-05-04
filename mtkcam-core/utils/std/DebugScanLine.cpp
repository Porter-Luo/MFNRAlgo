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
 * MediaTek Inc. (C) 2016. All rights reserved.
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
#define LOG_TAG "MtkCam/DebugScanLine"

#include "mtkcam-interfaces/utils/std/DebugScanLine.h"

#include <stdlib.h>
#include <string.h>

#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_UTILITY);

#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)

class DebugScanLineImp : public DebugScanLine {
 public:
  ~DebugScanLineImp();
  DebugScanLineImp();

  virtual void destroyInstance(void);
  virtual void drawScanLine(int imgWidth,
                            int imgHeight,
                            void* virtAddr,
                            int bufSize,
                            int imgStride);

 private:
  int drawCount;
};

DebugScanLineImp::DebugScanLineImp() : drawCount(0) {}

DebugScanLineImp::~DebugScanLineImp() {}

DebugScanLine* DebugScanLine::createInstance(void) {
  DebugScanLineImp* pDebugScanLineImp = new DebugScanLineImp();
  return pDebugScanLineImp;
}

void DebugScanLineImp::destroyInstance(void) {
  delete this;
}

void DebugScanLineImp::drawScanLine(int imgWidth,
                                    int imgHeight,
                                    void* virtAddr,
                                    int bufSize,
                                    int imgStride) {
  char propertyValue[256] = {'\0'};
  int i, value = 0, height = 0, width = 0, widthShift = 0, speed = 0,
         lineHeight = 0, displacement = 0, fullscreen;

  if (bufSize < imgStride * imgHeight) {
    MY_LOGD("buffer size < stride*height, doesn't draw scan line");
    return;
  }

  NSCam::Utils::Properties::property_get("vendor.debug.cam.scanline.value",
                                         propertyValue, "255");
  value = atoi(propertyValue);
  NSCam::Utils::Properties::property_get("vendor.debug.cam.scanline.height",
                                         propertyValue, "100");
  height = atoi(propertyValue);
  NSCam::Utils::Properties::property_get("vendor.debug.cam.scanline.width",
                                         propertyValue, "0");
  width = atoi(propertyValue);
  NSCam::Utils::Properties::property_get("vendor.debug.cam.scanline.widthShift",
                                         propertyValue, "0");
  widthShift = atoi(propertyValue);
  NSCam::Utils::Properties::property_get("vendor.debug.cam.scanline.speed",
                                         propertyValue, "100");
  speed = atoi(propertyValue);

  lineHeight = imgHeight * height / 800;
  displacement = (speed * drawCount / 5) % (imgHeight - lineHeight);

  MY_LOGD(
      "para:(w,h,s,VA,size)=(%d,%d,%d,%p,%d) prop:(v,h,w,s)=(%d,%d,%d,%d) "
      "line:(h,d)=(%d,%d)",
      imgWidth, imgHeight, imgStride, virtAddr, bufSize, value, width, height,
      speed, lineHeight, displacement);

  NSCam::Utils::Properties::property_get("vendor.debug.cam.scanline.fullscreen",
                                         propertyValue, "0");
  fullscreen = atoi(propertyValue);

  if (width > 0) {
    if (fullscreen) {
      for (i = 0; i < imgHeight; i++) {
        memset(reinterpret_cast<void*>(reinterpret_cast<char*>(virtAddr) +
                                       widthShift + imgStride * i),
               value, width);
      }
    } else {
      for (i = 0; i < lineHeight; i++) {
        memset(reinterpret_cast<void*>(reinterpret_cast<char*>(virtAddr) +
                                       widthShift + imgStride * displacement +
                                       imgStride * i),
               value, width);
      }
    }
  } else if (fullscreen) {
    memset(reinterpret_cast<void*>(virtAddr), value, bufSize);
  } else {
    memset(reinterpret_cast<void*>(reinterpret_cast<char*>(virtAddr) +
                                   imgStride * displacement),
           value, imgStride * lineHeight);
  }
  drawCount += 1;
  return;
}
