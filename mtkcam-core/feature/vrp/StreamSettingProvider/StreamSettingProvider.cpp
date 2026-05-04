/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2023. All rights reserved.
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

#define LOG_TAG "MtkCam/StreamSettingProvider"

#include <mtkcam-core/feature/vrp/StreamSettingProvider/StreamSettingProvider.h>
#include <mtkcam-core/feature/vrp/StreamSettingProvider/MCNRProvider.h>
#include <feature/vrp/inc/utils/VrpLog.h>

#include <utility>

CAM_ULOG_DECLARE_MODULE_ID(MOD_VRP);

using NSCam::v3::CoreDev::ResultStream;
using NSCam::Vrp::StreamType;

namespace NSCam {
namespace Vrp {

static const char* toFeatureIdName(FeatureId fid) {
  switch (fid) {
    case FID_HWME:
      return "FID_HWME";
    default:
      return "Unknown";
  }
}

void StreamSettingProvider::overrideStreamSettings(FeatureId fid,
                                                   ConfigResult& result) {
  switch (fid) {
    case FID_HWME:
      {
        MCNRProvider mcnrProvider;
        ResultStream resultStream;
        mcnrProvider.config(mParam);
        resultStream = mcnrProvider.getStreamSetting(OUT_MMAP, mStreamID);
        result.resultStreams.emplace_back(std::move(resultStream));
        // resultStream =
        //    mcnrProvider->getStreamSetting(OUT_CONF, mConfig, mParam);
        break;
      }
    default:
      {
        LOGE("Wrong FeatureId");
        break;
      }
  }
  LOGD("FeatureId: %s, StreamID: %ld", toFeatureIdName(fid), mStreamID);
}


};  // namespace Vrp
};  // namespace NSCam
