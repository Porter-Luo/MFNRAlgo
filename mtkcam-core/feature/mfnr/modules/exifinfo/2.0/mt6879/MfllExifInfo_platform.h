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
/* MediaTek Inc. (C) 2018. All rights reserved.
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
#ifndef FEATURE_MFNR_MODULES_EXIFINFO_2_0_MT6879_MFLLEXIFINFO_PLATFORM_H_
#define FEATURE_MFNR_MODULES_EXIFINFO_2_0_MT6879_MFLLEXIFINFO_PLATFORM_H_

#include <mtkcam-core/feature/mfnr/IMfllGyro.h>

#include <custom/debug_exif/dbg_exif_param.h>
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>

#include <cstdint>
#include <deque>
#include <string>
#include <unordered_map>

#if ((MFLL_MF_TAG_VERSION > 0) && (MFLL_MF_TAG_VERSION != 18))
#error "MT6879 only supports MF_TAG_VERSION 18"
#endif

namespace mfll {

enum MfllErr MfllExifInfo::updateInfo(IMfllNvram* pNvram) {
#if 1
  return MfllErr_NotSupported;
#else
  size_t chunkSize;
  const char* pChunk = pNvram->getChunkMfnr(&chunkSize);
  if (pChunk == NULL) {
    mfllLogE("get NVRAM chunk failed");
    return MfllErr_UnexpectedError;
  }
  char* pMutableChunk = const_cast<char*>(pChunk);

  /* reading NVRAM */
  NVRAM_CAMERA_FEATURE_MFLL_STRUCT* n =
      reinterpret_cast<NVRAM_CAMERA_FEATURE_MFLL_STRUCT*>(pMutableChunk);

  return MfllErr_Ok;
#endif
}

enum MfllErr MfllExifInfo::updateInfo(const MfllCoreDbgInfo_t& dbgInfo
                                      __attribute__((unused))) {
#if (MFLL_MF_TAG_VERSION > 0)
  using __namespace_mf(MFLL_MF_TAG_VERSION)::DEBUG_MF_TAG_T;

  std::unique_lock<std::mutex> _l(m_mutex);
  m_dataMap[DEBUG_MF_TAG_T::MF_TAG_CAPTURE_M] = dbgInfo.frameMaxCapture;
  m_dataMap[DEBUG_MF_TAG_T::MF_TAG_BLENDED_N] = dbgInfo.frameMaxBlend;
  m_dataMap[DEBUG_MF_TAG_T::MF_TAG_MAX_FRAME_NUMBER] = dbgInfo.frameCapture;
  m_dataMap[DEBUG_MF_TAG_T::MF_TAG_PROCESSING_NUMBER] = dbgInfo.frameBlend;

  /* iso & exposure */
  m_dataMap[DEBUG_MF_TAG_T::MF_TAG_EXPOSURE] = dbgInfo.exp;
  m_dataMap[DEBUG_MF_TAG_T::MF_TAG_ISO] = dbgInfo.iso;

  m_dataMap[DEBUG_MF_TAG_T::MF_TAG_RAW_WIDTH] = dbgInfo.width;
  m_dataMap[DEBUG_MF_TAG_T::MF_TAG_RAW_HEIGHT] = dbgInfo.height;
  m_dataMap[DEBUG_MF_TAG_T::MF_TAG_BLD_YUV_WIDTH] = dbgInfo.blend_yuv_width;
  m_dataMap[DEBUG_MF_TAG_T::MF_TAG_BLD_YUV_HEIGHT] = dbgInfo.blend_yuv_height;
  m_dataMap[DEBUG_MF_TAG_T::MF_TAG_AEVC_AE_EN] = dbgInfo.aevc_ae_en;
  m_dataMap[DEBUG_MF_TAG_T::MF_TAG_AEVC_LCSO_EN] = dbgInfo.aevc_lcso_en;
  m_dataMap[DEBUG_MF_TAG_T::MF_TAG_MFNR_ISO_TH] = dbgInfo.iso_th;

  CAT_LOGD("[CAT][MFNR] MF_TAG_CAPTURE_M:%d", dbgInfo.frameMaxCapture);
  CAT_LOGD("[CAT][MFNR] MF_TAG_BLENDED_N:%d", dbgInfo.frameMaxBlend);
#endif
  return MfllErr_Ok;
}

// ----------------------------------------------------------------------------
// extensions, for sendCommand(const std::string&, const std::deque<void*>&)
//
const std::unordered_map<
    std::string,
    std::function<enum MfllErr(IMfllExifInfo*, const std::deque<void*>&)>>*
getExtFunctionMap() {
  static std::unordered_map<
      std::string,
      std::function<enum MfllErr(IMfllExifInfo*, const std::deque<void*>&)>>
      sExtFunctions = {{"ADD_GYRO_INFO",
                        [](IMfllExifInfo * pExifInfo __attribute__((unused)),
                           const std::deque<void*> dataset
                           __attribute__((unused))) -> enum MfllErr{
                                                        return MfllErr_Ok;
                           }
                      }};

return &sExtFunctions;
}
}  // namespace mfll

#endif  // FEATURE_MFNR_MODULES_EXIFINFO_2_0_MT6879_MFLLEXIFINFO_PLATFORM_H_

