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

#ifndef HW_AOV_SRC_CORE_PROPCOMPONENT_H_
#define HW_AOV_SRC_CORE_PROPCOMPONENT_H_

#include <mtkcam-interfaces/utils/debug/Properties.h>

#include "Component.h"
#include "SystemLog.h"

class PropComponent: public Component<PropComponent> {
 public:
  PropComponent() {}

  ~PropComponent() {}

  int startImpl(UserParam& userParam) {
    LOG_INF("pop component start(%p)+", &userParam);

    userParam.debug_level[AOV_LOG_ID_BASE] =
      NSCam::Utils::Properties::property_get_int32(
        "vendor.aovdebug.base", AOV_LOG_LEVEL_INFO);

    userParam.debug_level[AOV_LOG_ID_RED] =
      NSCam::Utils::Properties::property_get_int32(
        "vendor.aovdebug.red", AOV_LOG_LEVEL_INFO);

    userParam.debug_level[AOV_LOG_ID_AOV] =
      NSCam::Utils::Properties::property_get_int32(
        "vendor.aovdebug.aov", AOV_LOG_LEVEL_INFO);

    userParam.debug_level[AOV_LOG_ID_TLSF] =
      NSCam::Utils::Properties::property_get_int32(
        "vendor.aovdebug.tlsf", AOV_LOG_LEVEL_INFO);

    userParam.debug_level[AOV_LOG_ID_2A] =
      NSCam::Utils::Properties::property_get_int32(
        "vendor.aovdebug.2a", AOV_LOG_LEVEL_INFO);

    userParam.debug_level[AOV_LOG_ID_TUNING] =
      NSCam::Utils::Properties::property_get_int32(
        "vendor.aovdebug.tuning", AOV_LOG_LEVEL_INFO);

    userParam.debug_level[AOV_LOG_ID_SENSOR] =
      NSCam::Utils::Properties::property_get_int32(
        "vendor.aovdebug.sensor", AOV_LOG_LEVEL_INFO);

    userParam.debug_level[AOV_LOG_ID_SENIF] =
      NSCam::Utils::Properties::property_get_int32(
        "vendor.aovdebug.senif", AOV_LOG_LEVEL_INFO);

    userParam.debug_level[AOV_LOG_ID_UISP] =
      NSCam::Utils::Properties::property_get_int32(
        "vendor.aovdebug.uisp", AOV_LOG_LEVEL_INFO);

    userParam.debug_level[AOV_LOG_ID_AIE] =
      NSCam::Utils::Properties::property_get_int32(
        "vendor.aovdebug.aie", AOV_LOG_LEVEL_INFO);

    userParam.debug_level[AOV_LOG_ID_APU] =
      NSCam::Utils::Properties::property_get_int32(
        "vendor.aovdebug.apu", AOV_LOG_LEVEL_INFO);

    userParam.trace_perf =
      NSCam::Utils::Properties::property_get_int32(
        "vendor.aovtrace.perf", 0);

    userParam.disable_fusion =
      NSCam::Utils::Properties::property_get_int32(
        "vendor.aov.disable.fusion", 0);

    userParam.debug_drv_clk =
      NSCam::Utils::Properties::property_get_int32(
        "vendor.aovdebug.clk", 0);

    userParam.debug_drv_spm =
      NSCam::Utils::Properties::property_get_int32(
        "vendor.aovdebug.spm", 0);

    userParam.debug_drv_time =
      NSCam::Utils::Properties::property_get_int32(
        "vendor.aovdebug.time", 0);

    userParam.debug_drv_bypass =
      NSCam::Utils::Properties::property_get_int32(
        "vendor.aovdebug.bypass", 0);

    LOG_INF("pop component start(%p)-", &userParam);

    return 0;
  }

  int stopImpl() {
    LOG_INF("pop component stop+");
    LOG_INF("pop component stop-");

    return 0;
  }
};

#endif  // HW_AOV_SRC_CORE_PROPCOMPONENT_H_
