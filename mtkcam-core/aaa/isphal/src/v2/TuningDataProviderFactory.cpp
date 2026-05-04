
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
/* MediaTek Inc. (C) 2020. All rights reserved.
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
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#define LOG_TAG "TuningDataProviderFactory"

#include <ITuningDataProvider.h>
#include <TuningDataProviderIPCClient.h>
#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOGE
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
#include <tuning/TuningDataProvider.h>
#include <memory>

namespace mtk {
namespace isphal {
namespace v1 {

std::shared_ptr<mtk::isphal::v1::ITuningDataProvider>
mtk::isphal::v1::ITuningDataProvider::createInstance(size_t sensor_index,
                                                     size_t sensor_dev_id,
                                                     uint64_t user_id,
                                                     size_t sensor_id) {
  std::shared_ptr<ITuningDataProvider> provider;
  static int32_t ipc_enabled = -1;

  if (ipc_enabled == -1) {
    // Check if ipc mode only at the first time.
    ipc_enabled = mtk::isphal::FORCE_GET_PROP("vendor.debug.cameraipc.mode", 0);
  }

  MTKISPHAL_LOGD(
      "[%s] sensor_index:%lu, sensor_id:%lu sensor_dev_id:%lu, user_id:0x%lux, "
      "ipc_enabled:%d", __FUNCTION__, sensor_index, sensor_id, sensor_dev_id,
      user_id, ipc_enabled);

  // create ITuningDataProvider
  /* if (ipc_enabled > 0) {
    provider = mtk::ipc::TuningDataProviderIPCClient::createInstance(
        sensor_index, sensor_dev_id, user_id);
  } else { */
    provider = mtk::isphal::v1_0::TuningDataProvider::createInstance(
        sensor_index, sensor_dev_id, user_id, sensor_id);
  // }

  return provider;
}

}  // namespace v1
}  // namespace isphal
}  // namespace mtk
