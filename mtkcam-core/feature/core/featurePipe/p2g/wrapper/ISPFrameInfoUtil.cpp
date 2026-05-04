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

#include <p2g/wrapper/ISPFrameInfoUtil.h>
#include <mtkcam-core/isphal/IspControlBasic.h>

#include <algorithm>
#include <memory>

#include "../DebugControl.h"
#define PIPE_CLASS_TAG "P2ISPFrameInfoUtil"
#define PIPE_TRACE TRACE_P2ISP_FRAME_INFO_UTIL
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_P2GMGR);

using mtk::isphal::P2ISPFrameMetadataInfo;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

using mtk::isphal::msyuv_dsMode;
using mtk::isphal::WarpingParam;
using mtk::isphal::P2ISPFrameMetadataInfo;

msyuv_dsMode toISPDsMode(MCNR::DSMode dsMode, bool isSS) {
  if (isSS) return mtk::isphal::kmsyuv_dsModeSS;

  switch (dsMode) {
    case MCNR::DSMode::D2:
      return mtk::isphal::kmsyuv_dsMode2;
    case MCNR::DSMode::D4:
      return mtk::isphal::kmsyuv_dsMode4;
    case MCNR::DSMode::D42:
      return mtk::isphal::kmsyuv_dsMode42;
    default:
      MY_LOGW("invalid DSMode(%s), use kmsyuv_dsMode2", MCNR::toName(dsMode));
      return mtk::isphal::kmsyuv_dsMode2;
  }
}

ISPFrameInfoUtil::ISPFrameInfoUtil()
    : mLatestInfo(nullptr), mSlotId(0) {
  std::generate(mMetaInfos.begin(), mMetaInfos.end(), []() {
      return std::make_shared<P2ISPFrameMetadataInfo>();
  });
}

std::shared_ptr<P2ISPFrameMetadataInfo>
ISPFrameInfoUtil::get() {
  return mMetaInfos.at((mSlotId++) & (POOL_SIZE-1));
}

std::shared_ptr<P2ISPFrameMetadataInfo>
ISPFrameInfoUtil::update(const FrameSetting& setting,
                         const MCNR::DSInfo& dsInfo,
                         const MCNR::LowPowerMode& lowPowerMode) {
  TRACE_FUNC_ENTER();

  auto makeCopyInfo = [&]() {
    std::shared_ptr<P2ISPFrameMetadataInfo> newInfo = get();
    *newInfo = *mLatestInfo;  // copy content
    return newInfo;
  };

  if (mLatestInfo == nullptr) {
    mLatestInfo = buildTemplate(setting, dsInfo, lowPowerMode);
  } else {
    std::shared_ptr<P2ISPFrameMetadataInfo> temp = nullptr;
    const bool& isSS =
      setting.mLowPowerSwitch && lowPowerMode == MCNR::LowPowerMode::SS;

    {
      int32_t newValue = setting.mTNROff ? dsInfo.mTotal - 1 :
                         isSS ? 2 : dsInfo.mTotal;
      if (mLatestInfo->tnr_total_scale != newValue) {
        temp = temp ? temp : makeCopyInfo();
        temp->tnr_total_scale = newValue;
      }
    }
    {
      int32_t newValue = setting.mTNRFrameNo;
      if (mLatestInfo->tnr_frame_index != newValue) {
        temp = temp ? temp : makeCopyInfo();
        temp->tnr_frame_index = newValue;
      }
    }
    {
      bool newValue = setting.mTNROff;
      if (mLatestInfo->mcnr_isp_info.VLPNR_EN != newValue) {
        temp = temp ? temp : makeCopyInfo();
        temp->mcnr_isp_info.VLPNR_EN = newValue;
      }
    }
    {
      uint8_t newValue = setting.mResetTNC ? 1 : 0;
      if (mLatestInfo->p2_tnc_one_shot != newValue) {
        temp = temp ? temp : makeCopyInfo();
        temp->p2_tnc_one_shot = newValue;
      }
    }
    {
      const MRect& newValue = setting.mPassData->mF1DipZoomROI.toMRect();
      if (mLatestInfo->p2_tncs_crop_info != newValue) {
        temp = temp ? temp : makeCopyInfo();
        temp->p2_tncs_crop_info = newValue;
      }
    }
    {
      const MSize& newValue = setting.mPassData->mStaticPassValue->mF0DipInSize;
      if (mLatestInfo->p2_tnc_target_size_f0 != newValue) {
        temp = temp ? temp : makeCopyInfo();
        temp->p2_tnc_target_size_f0 = newValue;
      }
    }
    {
      const MSize& newValue = setting.mPassData->mStaticPassValue->mF1DipInSize;
      if (mLatestInfo->p2_tnc_target_size_f1 != newValue) {
        temp = temp ? temp : makeCopyInfo();
        temp->p2_tnc_target_size_f1 = newValue;
      }
    }
    {
      const MRect& newValue = setting.mPassData->mF0DipZoomROI.toMRect();
      if (mLatestInfo->p2_tnc_crop_info != newValue) {
        temp = temp ? temp : makeCopyInfo();
        temp->p2_tnc_crop_info = newValue;
      }
    }
    {
      const int32_t& newValue = (int32_t)(toISPDsMode(
          setting.mPassData->mStaticPassValue->mDSMode, isSS));
      if (mLatestInfo->sw_ds_mode != newValue) {
        temp = temp ? temp : makeCopyInfo();
        temp->sw_ds_mode = newValue;
      }
    }
    bool isdiff_warping_region = false;
    {
      const auto& warpInfo = setting.mPassData->mP1F0Desc.mWarpInfo;
      if (warpInfo.valid()) {
        auto& param = mLatestInfo->p2_warping_region;
        if (param.CRT_POINT_X0 != (MUINT32)warpInfo.mPts.mX0Y0.x ||
            param.CRT_POINT_Y0 != (MUINT32)warpInfo.mPts.mX0Y0.y ||
            param.CRT_POINT_X1 != (MUINT32)warpInfo.mPts.mX0Y1.x ||
            param.CRT_POINT_Y1 != (MUINT32)warpInfo.mPts.mX0Y1.y ||
            param.CRT_POINT_X2 != (MUINT32)warpInfo.mPts.mX1Y0.x ||
            param.CRT_POINT_Y2 != (MUINT32)warpInfo.mPts.mX1Y0.y ||
            param.CRT_POINT_X3 != (MUINT32)warpInfo.mPts.mX1Y1.x ||
            param.CRT_POINT_Y3 != (MUINT32)warpInfo.mPts.mX1Y1.y) {
          temp = temp ? temp : makeCopyInfo();
          temp->p2_warping_region.CRT_POINT_X0 = (MUINT32)warpInfo.mPts.mX0Y0.x;
          temp->p2_warping_region.CRT_POINT_Y0 = (MUINT32)warpInfo.mPts.mX0Y0.y;
          temp->p2_warping_region.CRT_POINT_X1 = (MUINT32)warpInfo.mPts.mX0Y1.x;
          temp->p2_warping_region.CRT_POINT_Y1 = (MUINT32)warpInfo.mPts.mX0Y1.y;
          temp->p2_warping_region.CRT_POINT_X2 = (MUINT32)warpInfo.mPts.mX1Y0.x;
          temp->p2_warping_region.CRT_POINT_Y2 = (MUINT32)warpInfo.mPts.mX1Y0.y;
          temp->p2_warping_region.CRT_POINT_X3 = (MUINT32)warpInfo.mPts.mX1Y1.x;
          temp->p2_warping_region.CRT_POINT_Y3 = (MUINT32)warpInfo.mPts.mX1Y1.y;
          isdiff_warping_region = true;
        }
      }
    }
    {
      const MSize& newValue = setting.mPassData->mStaticPassValue->mME0Size;
      if (mLatestInfo->me_l0_size != newValue) {
        temp = temp ? temp : makeCopyInfo();
        temp->me_l0_size = newValue;
      }
    }
    {
      const bool& newValue = setting.mPassData->mStaticPassValue->mIsPureME;
      if (mLatestInfo->openme_en != newValue) {
        temp = temp ? temp : makeCopyInfo();
        temp->openme_en = newValue;
      }
    }
    if (temp) {
      MY_LOGD("use a new P2ISPFrameMetaInfo, reqNo=%u, slotId=%d "
              "tnr_total_scale(%d), tnr_frame_index(%d), "
              "mcnr_isp_info_VLPNR_EN(%d), tnc_one_shot(%d), "
              "tncs_crop_info(%d), p2_tnc_crop_info(%d)\n"
              "p2_tnc_target_size_f0(%d), p2_tnc_target_size_f1(%d), "
              "sw_ds_mode(%d), openme(%d), warping_region(%d), "
              "me_l0_size(%dx%d)",
              setting.mReqNo, mSlotId,
              temp->tnr_total_scale != mLatestInfo->tnr_total_scale,
              temp->tnr_frame_index != mLatestInfo->tnr_frame_index,
              temp->mcnr_isp_info.VLPNR_EN !=
                mLatestInfo->mcnr_isp_info.VLPNR_EN,
              temp->p2_tnc_one_shot != mLatestInfo->p2_tnc_one_shot,
              temp->p2_tncs_crop_info != mLatestInfo->p2_tncs_crop_info,
              temp->p2_tnc_crop_info != mLatestInfo->p2_tnc_crop_info,
              temp->p2_tnc_target_size_f0 != mLatestInfo->p2_tnc_target_size_f0,
              temp->p2_tnc_target_size_f1 != mLatestInfo->p2_tnc_target_size_f1,
              temp->sw_ds_mode != mLatestInfo->sw_ds_mode,
              temp->openme_en != mLatestInfo->openme_en,
              isdiff_warping_region,
              temp->me_l0_size.w, temp->me_l0_size.h);
      mLatestInfo = temp;
    }
  }
  return mLatestInfo;
  // MY_LOGD("reqNo=%u, slot=%zu", reqNo, slot);
  TRACE_FUNC_EXIT();
}

std::shared_ptr<P2ISPFrameMetadataInfo>
ISPFrameInfoUtil::buildTemplate(const FrameSetting& setting,
                                const MCNR::DSInfo& dsInfo,
                                const MCNR::LowPowerMode& lowPowerMode) {
  auto& info = mLatestInfo;
  info = get();
  info->tnr_total_scale =
      setting.mTNROff ? dsInfo.mTotal - 1 : dsInfo.mTotal;
  info->tnr_frame_index = (int32_t)setting.mTNRFrameNo;
  info->sw_ds_mode = (int32_t)(toISPDsMode(
      setting.mPassData->mStaticPassValue->mDSMode,
      setting.mLowPowerSwitch && lowPowerMode == MCNR::LowPowerMode::SS));
  info->mcnr_isp_info.INLINE_WARP =
      setting.mPassData->mStaticPassValue->mIsInlineWarp;
  info->mcnr_isp_info.PFT_EN = setting.mPassData->mStaticPassValue->mPFTEnable;
  info->mcnr_isp_info.MMG_MODE = setting.mPassData->mStaticPassValue->mMMG_Mode;
  info->mcnr_isp_info.VLPNR_EN = setting.mTNROff;
  info->mcnr_isp_info.IDI_OFF =
                            setting.mPassData->mStaticPassValue->mIDIRemoval;
  info->p2_tncs_crop_info =
    setting.mPassData->mF1DipZoomROI.toMRect();
  info->p2_tnc_target_size_f0 =
    setting.mPassData->mStaticPassValue->mF0DipInSize;
  info->p2_tnc_target_size_f1 =
    setting.mPassData->mStaticPassValue->mF1DipInSize;
  info->p2_tnc_crop_info =
    setting.mPassData->mF0DipZoomROI.toMRect();
  info->p2_tnc_one_shot = setting.mResetTNC ? 1 : 0;
  if (setting.mPassData->mP1F0Desc.mWarpInfo.valid()) {
    const auto& warpInfo = setting.mPassData->mP1F0Desc.mWarpInfo;
    auto& param = info->p2_warping_region;
    param.CRT_EN = 1;
    param.CRT_IN_WD = warpInfo.mInSize.w;
    param.CRT_IN_HT = warpInfo.mInSize.h;
    param.CRT_CROP_WD = warpInfo.mOutSize.w;
    param.CRT_CROP_HT = warpInfo.mOutSize.h;
    param.CRT_POINT_X0 = (MUINT32)warpInfo.mPts.mX0Y0.x;
    param.CRT_POINT_Y0 = (MUINT32)warpInfo.mPts.mX0Y0.y;
    param.CRT_POINT_X1 = (MUINT32)warpInfo.mPts.mX0Y1.x;
    param.CRT_POINT_Y1 = (MUINT32)warpInfo.mPts.mX0Y1.y;
    param.CRT_POINT_X2 = (MUINT32)warpInfo.mPts.mX1Y0.x;
    param.CRT_POINT_Y2 = (MUINT32)warpInfo.mPts.mX1Y0.y;
    param.CRT_POINT_X3 = (MUINT32)warpInfo.mPts.mX1Y1.x;
    param.CRT_POINT_Y3 = (MUINT32)warpInfo.mPts.mX1Y1.y;
  }
  info->me_l0_size = setting.mPassData->mStaticPassValue->mME0Size;

  return info;
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
