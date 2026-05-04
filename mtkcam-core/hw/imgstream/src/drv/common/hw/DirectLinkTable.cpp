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

#define LOG_TAG "imgstream-ModuleFunc"

#include <stdint.h>

#include <linux/types.h>

#include <ctrl_meta.h>
#include <hw_definition.h>

#include "ImgS-Logs.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Trace.h"
#include "ModuleFunc.h"

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOG4(...)  MY_LOGI_IF(gLogLevel >= 4, __VA_ARGS__)  // V
#define MY_LOG3(...)  MY_LOGI_IF(gLogLevel >= 3, __VA_ARGS__)  // D
#define MY_LOG2(...)  MY_LOGI_IF(gLogLevel >= 2, __VA_ARGS__)  // I
#define MY_LOG1(...)  MY_LOGI_IF(gLogLevel >= 1, __VA_ARGS__)  // W
#define MY_LOG0(...)  MY_LOGI_IF(gLogLevel >= 0, __VA_ARGS__)  // E

/******************************************************************************
 *
 ******************************************************************************/
static int gLogLevel = imgs_property_get_int32(
  "persist.vendor.camera.imgstream.DirectLinkTable.loglevel",
  2);   // I-level

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSImgStream {

/**
 * Function Declaration
 * (Implemented in ModuleFunc.cpp)
 */
bool DirectLinkTableUpdate(const UpdateDirectLinkTableParams& args);


bool updateDirectLinkTable(const UpdateDirectLinkTableParams& args) {
  bool ret = DirectLinkTableUpdate(args);

  MY_LOGI_IF(
      (gLogLevel >= 3 || args.isDeviceTuningEnabled),
      "dl_table=%s",
      ::toString(reinterpret_cast<struct dltb_t*>(args.dl_table)).c_str());
  return ret;
}

}   // namespace NSImgStream
}   // namespace NSCam
