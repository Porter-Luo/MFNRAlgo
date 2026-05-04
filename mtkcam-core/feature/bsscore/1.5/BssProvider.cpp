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
#include <1.5/BssProvider.h>

#define LOG_TAG "BssProvider"

#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_LIB_BSS);
#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)

std::shared_ptr<BSSCore::IBssProvider> BSSCore::IBssProvider::createInstance() {
  return std::make_shared<BSSCore::BssProvider>();
}

BSSCore::BssFlow BSSCore::BssProvider::queryBssFlow(
    const NSCam::IMetadata* pAppMeta) {
  BssFlow ret{};

  MINT32 enableZipwithBss = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.bss.zip.left", 0);

  MINT32 zipwithbss = 0;
  if (!NSCam::IMetadata::getEntry<MINT32>(
          pAppMeta, MTK_MFNR_FEATURE_DO_ZIP_WITH_BSS, zipwithbss)) {
    MY_LOGD("%s: cannot get MTK_MFNR_FEATURE_DO_ZIP_WITH_BSS", __FUNCTION__);
  }

  MINT32 postproc_feature = -1;
  if (!NSCam::IMetadata::getEntry<MINT32>(
          pAppMeta, MTK_POSTPROCDEV_CAPTURE_HINT_MULTIFRAME_FEATURE,
          postproc_feature)) {
    MY_LOGD("%s: cannot get MTK_POSTPROCDEV_CAPTURE_HINT_MULTIFRAME_FEATURE",
            __FUNCTION__);
  }

  MY_LOGD("%s: MTK_MFNR_FEATURE_DO_ZIP_WITH_BSS:%d, property:%d", __FUNCTION__,
          zipwithbss, enableZipwithBss);

  if (zipwithbss == 1 && enableZipwithBss > 0) {
    ret = BssFlow_Isp_Hidl_Left;
  } else if (postproc_feature == MTK_POSTPROCDEV_CAPTURE_HINT_MULTIFRAME_BSS) {
    ret = BssFlow_Engine;
  } else {
    ret = BssFlow_Normal;
  }

  MY_LOGD("%s: BSS flow:%d", __FUNCTION__, ret);
  return ret;
}
