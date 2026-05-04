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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_FEATUREPIPE_CAPTURETUNINGPROVIDER_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_FEATUREPIPE_CAPTURETUNINGPROVIDER_H_

#include <mtkcam-interfaces/def/common.h>
#include <mtkcam-interfaces/utils/metadata/IMetadata.h>

#include <isp_tuning_cam_info.h>

#include <memory>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

class CaptureTuningProvider {
 public:
  explicit CaptureTuningProvider(MINT32 sensor_id);
  ~CaptureTuningProvider();

 public:
  /**
   * CaptureTuningProvider provides tuning quering and data storage.
   * The queried tuning data would be keep until instance destructed.
   * @param hal_meta The given metadata to query tuning. From it, util gets
   * feature hint and CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO.
   * @param stage The given stage to query tuning.
   * @param force If MFALSE, return the last queried tuning if any.
   * If MTRUE, util queries and return new tuning data.
   * @return The shared_ptr of the tuning structure user queried.
   * @note Recommend using this API to query tuning.
   */
  template<typename T> std::shared_ptr<T> query(
          NSCam::IMetadata* hal_meta,
          NSIspTuning::EStage_T stage,
          MBOOL force = MFALSE,
          NSCam::IMetadata* app_meta = nullptr);


  /**
   * This API is used when there is no CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO
   * in hal_meta because we query the tuning before the buffer generated.
   * @param feature The given feature to query tuning.
   * @param stage The given stage to query tuning.
   * @param force If MFALSE, return the last queried tuning if any.
   * If MTRUE, util queries and return new tuning data.
   * @return The shared_ptr of the tuning structure user queried.
   * @note Recommend using this API to query tuning.
   */
  template<typename T> std::shared_ptr<T> query(
          NSIspTuning::EFeature_T feature,
          NSIspTuning::EStage_T stage,
          NSIspTuning::EFlash_T flash = NSIspTuning::EFlash_No,
          MBOOL force = MFALSE,
          int sensorMode = -1);

  /**
   * CaptureTuningProvider provides cache machanism. If you have queried
   * specific tuning before, you could use this API to get the latest result.
   * You would get assert if get without query beforehand.
   * @return The shared_ptr of the tuning structure user queried.
   * @note Recommend using this API to get tuning which is queried before.
   */
  template<typename T> std::shared_ptr<T> get();

  /**
   * @note Special use for debug or workaround.
   */
  template<typename T> std::shared_ptr<T> query(
          const CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO &qry,
          MBOOL force = MFALSE);

 private:
  class CaptureTuningProviderImpl;
  std::unique_ptr<CaptureTuningProviderImpl> provider_;
};  // class CaptureTuningProvider

};  // namespace NSCapture
};  // namespace NSFeaturePipe
};  // namespace NSCamFeature
};  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_FEATUREPIPE_CAPTURETUNINGPROVIDER_H_
