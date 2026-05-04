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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_WRAPPER_ISPHAL_LOG_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_WRAPPER_ISPHAL_LOG_H_

#include <mtkcam-interfaces/def/common.h>
#include <mtkcam-interfaces/isphal/IHalISPAdapter.h>
#include <mtkcam-core/isphal/IspControlBasic.h>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

#ifndef P2G_TO_STR
inline const char* toStr(const char* str) {
  return str ? str : "";
}
#define P2G_TO_STR
#endif  // P2G_TO_STR

inline const char* toName(mtk::isphal::kIspWPEType type) {
  switch (type) {
  case mtk::isphal::kIspWPEType::kWPE_EIS:  return "WPE_EIS";
  case mtk::isphal::kIspWPEType::kWPE_TNR:  return "WPE_TNR";
  case mtk::isphal::kIspWPEType::kWPE_LITE: return "WPE_LITE";
  default:                                  return "unknown";
  }
}

template <typename Log>
void print(Log& log,
           const mtk_halisp_metaset& meta,
           const char* prefix = NULL) {
  log.print("%s(%p/%p)", toStr(prefix), meta.appMeta, meta.halMeta);
}

template <typename Log>
void print(Log& log,
           const mtk::isphal::Buffer& buffer,
           const char* prefix = NULL,
           bool force = false) {
  int fd = buffer.getFd();
  size_t offset = 0;
  auto va = buffer.getVa();
  size_t size = buffer.getBufferSize();

  if (force || fd >= 0) {
    log.print("%sfd/offset=(%d/%zu) va=%p size=%zu\n",
              toStr(prefix), fd, offset, va, size);
  }
}

template <typename Log>
void print(Log& log,
           const mtk::isphal::ImageBuffer& img,
           const char* prefix = NULL) {
  log.print("%ssize(%zux%zu)",
            toStr(prefix), img.getWidth(), img.getHeight());
  if (img.getColorSpace() != mcam::Dataspace::UNKNOWN) {
    log.print(" ColorSpace: %s\n",
              mcam::queryDataspaceName(img.getColorSpace()).c_str());
  }
}

template <typename Log>
void print(Log& log, const mtk::isphal::PQInfo& pq,
           const char* prefix = NULL) {
  log.print("%sPQid=%d crop size(%dx%d) scale size(%dx%d)"
            " serial_id(%d) ctrl(%d)\n",
            toStr(prefix), pq.serial_id,
            pq.CropSize.width, pq.CropSize.height,
            pq.OutSize.width, pq.OutSize.height,
            pq.serial_id, pq.ctrl);
}

template <typename Log>
void print(Log& log, const mtk::isphal::WPEInfo& wpe,
           const char* prefix = NULL) {
  log.print("%sWPE type(%s) is_motion(%d)\n",
            toStr(prefix), toName(wpe.buf_id), wpe.is_motion);
}

template <typename Log>
void print(Log& log, const mtk::isphal::CropRzInfo& crp,
           const char* prefix = NULL) {
  log.print("%s Crp(%d,%d, %dx%d) out(%dx%d)\n",
            toStr(prefix), crp.crop_ofst.width, crp.crop_ofst.height,
            crp.crop_size.width, crp.crop_size.height,
            crp.out_size.width, crp.out_size.height);
}


template <typename Log>
void print(Log& log, const mtk::isphal::P2ISPFrameMetadataInfo& meta,
           const char* prefix = NULL) {
  log.print("%s\n", prefix);
  log.print("tnr_total_scale = %d\n", meta.tnr_total_scale);
  log.print("tnr_frame_index = %d\n", meta.tnr_frame_index);
  log.print("sw_ds_mode = %d\n", meta.sw_ds_mode);
  log.print("me_l0_size = (%dx%d)\n", meta.me_l0_size.w, meta.me_l0_size.h);
  log.print("p2_tncs_crop_info = (%d,%d)@(%dx%d)\n",
            meta.p2_tncs_crop_info.p.x, meta.p2_tncs_crop_info.p.y,
            meta.p2_tncs_crop_info.s.w, meta.p2_tncs_crop_info.s.h);
  log.print("p2_tnc_target_size_f0 = (%dx%d)\n",
            meta.p2_tnc_target_size_f0.w, meta.p2_tnc_target_size_f0.h);
  log.print("p2_tnc_target_size_f1 = (%dx%d)\n",
            meta.p2_tnc_target_size_f1.w, meta.p2_tnc_target_size_f1.h);
  log.print("p2_tnc_crop_info = (%d,%d)@(%dx%d)\n",
            meta.p2_tnc_crop_info.p.x, meta.p2_tnc_crop_info.p.y,
            meta.p2_tnc_crop_info.s.w, meta.p2_tnc_crop_info.s.h);
  log.print("p2_tnc_one_shot = %u\n", meta.p2_tnc_one_shot);
  log.print("p2in_sw_crop_region = (%d,%d)@(%dx%d)\n",
            meta.p2in_sw_crop_region.p.x, meta.p2in_sw_crop_region.p.y,
            meta.p2in_sw_crop_region.s.w, meta.p2in_sw_crop_region.s.h);
  log.print("MCNRIspInfo: INLINE_WARP=%d, PFT_EN=%d, MMG_MODE=%d,"
            "VLPNR_EN=%d, IDI_OFF=%d\n",
            meta.mcnr_isp_info.INLINE_WARP, meta.mcnr_isp_info.PFT_EN,
            meta.mcnr_isp_info.MMG_MODE,
            meta.mcnr_isp_info.VLPNR_EN, meta.mcnr_isp_info.IDI_OFF);
  log.print("MCNRIspInfo: CRT_EN=%u, CRT_IN_WD=%u, CRT_IN_HT=%u, "
            "CRT_CROP_WD=%u, CRT_CROP_HT=%u, "
            "CRT_POINT_X0=%u, CRT_POINT_Y0=%u, "
            "CRT_POINT_X1=%u, CRT_POINT_Y1=%u, "
            "CRT_POINT_X2=%u, CRT_POINT_Y2=%u, "
            "CRT_POINT_X3=%u, CRT_POINT_Y3=%u\n",
            meta.p2_warping_region.CRT_EN,
            meta.p2_warping_region.CRT_IN_WD,
            meta.p2_warping_region.CRT_IN_HT,
            meta.p2_warping_region.CRT_CROP_WD,
            meta.p2_warping_region.CRT_CROP_HT,
            meta.p2_warping_region.CRT_POINT_X0,
            meta.p2_warping_region.CRT_POINT_Y0,
            meta.p2_warping_region.CRT_POINT_X1,
            meta.p2_warping_region.CRT_POINT_Y1,
            meta.p2_warping_region.CRT_POINT_X2,
            meta.p2_warping_region.CRT_POINT_Y2,
            meta.p2_warping_region.CRT_POINT_X3,
            meta.p2_warping_region.CRT_POINT_Y3);
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_WRAPPER_ISPHAL_LOG_H_
