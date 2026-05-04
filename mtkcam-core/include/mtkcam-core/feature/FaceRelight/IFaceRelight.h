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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_FACERELIGHT_IFACERELIGHT_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_FACERELIGHT_IFACERELIGHT_H_

#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
#include <mtkcam-interfaces/utils/metadata/IMetadata.h>
#include <mtkcam-interfaces/def/common.h>

#include <faces.h>

#include <memory>
#include <vector>

namespace NSCam {
namespace FR {
/**
 * This is the interface of FR (face relighting) which is an algorithm
 * lighting up the face naturally to make the image more endearing.
 * There are two processing stages. First, "skinMapCalculate" is used to
 * extract the skin area of face and nearby region to be lighted up.
 * Second, "faceRelight" is used to calculate the LSM (luminance scaling map)
 * and light the face with LSM.
 * To reduce the memory usage, the interface provide "setWorkingMem" to reuse
 * the working buffer between FR and your capture algorithm.
 * Call sequence: createInstance -> init -> setWorkingMem ->
 * skinMapCalculate -> faceRelight
 */
class IFaceRelight {
 public:
  /**
   * Creator of FR instance.
   * @param hal_meta We would parse fd info from metadata.
   * @return The shared_ptr of IFaceRelight
   */
  struct Param {
    IMetadata *hal_meta = nullptr;
    MINT32 sensor_id = -1;
  };
  static std::shared_ptr<IFaceRelight> createInstance(const Param& param);

  /**
   * Init function of FR. This should be called before other APIs called.
   * @param skin_yuv_size The size of input yuv in "generateSkinMap".
   * @param lsm_yuv_size The size of input yuv in "faceRelight".
   * @param input_yuv_size The size of yuv to be processed in "faceRelight".
   * @param output_yuv_size The size of processed yuv in "faceRelight".
   * @param hal_meta We would parse AE/AWB info from metadata.
   */
  struct Config {
    MSize skin_yuv_size;    // input of generateSkinMap
    MSize input_yuv_size;   // input: yuv to be processed of relighting
    MSize output_yuv_size;  // output: output of relighting
    IMetadata *hal_meta = nullptr;
    MINT32 sensor_id = -1;
  };
  virtual void init(const Config& config) = 0;

  /**
   * This API would set up and allocate the working buffers for processing.
   * To reduce the memory footprint, user is allowed to set existing and unused
   * buffer to FR. FR tries to match the buffers and reuse as much as possible.
   * @param reuse The buffer from user to be reused.
   * @note The function should be called before "generateSkinMap"/"faceRelight"
   * @note The IImageBuffer should be unlocked. FR would lock the
   * buffer if it is suitable to be reuse. If fail to lock the buffer,
   * assertion would be triggered.
   * @note Should not be called before init.
   */
  virtual void setWorkingMem(
          const std::vector<std::shared_ptr<mcam::IImageBuffer>>& reuse) = 0;

  /**
   * This API returns the size of working buffer of FR processing.
   * @param wm_size The size of working buffer.
   * @note Should be called after init.
   */
  virtual void queryWorkingMem(std::vector<MUINT32>& wm_size) = 0;

  /**
   * Phase-1 processing of FR. Use P1 yuv to generate skin map area to guide
   * which area to be lighted.
   * @param skin_yuv The yuv is from P1 which is linear and not applied
   * any ISP effect. Size of skin_yuv should be greater than 800x600.
   * The FOV should be full.
   */
  struct skinMapCalculatePack {
    mcam::IImageBuffer *skin_yuv = nullptr;
  };
  virtual void skinMapCalculate(const struct skinMapCalculatePack& pack) = 0;

  /**
   * Wait for skinMapCalculate.
   */
  virtual void waitSkinMapCalculation() = 0;

  /**
   * Phase-2 processing of FR. Use P2 yuv to generate LSM and light up the
   * full size yuv.
   * @param lsm_yuv The resized yuv of input_yuv to speed up lsm calculation.
   * @param input_yuv The input yuv to be processed which is full size.
   * @param output_yuv The processed output yuv which faces are lighted.
   * @note lsm_yuv and input_yuv should be output of DIP.
   * @note output_yuv should be input of PQ-DIP.
   */
  struct relightPack {
    mcam::IImageBuffer *lsm_yuv = nullptr;
    mcam::IImageBuffer *input_yuv = nullptr;
    mcam::IImageBuffer *output_yuv = nullptr;
  };
  virtual void relight(const struct relightPack& pack) = 0;

  /**
   * Accessor
   * @return If init() called.
   */
  virtual MBOOL isInited() = 0;

  /**
   * Accessor
   * @return If setWorkingMem() called.
   */
  virtual MBOOL isWorkingMemSet() = 0;

  /**
   * Accessor
   * @return If skinMapCalculate() called.
   */
  virtual MBOOL isSkinMapCalCalled() = 0;

  /**
   * Accessor
   * @return The timestamp of the instance created.
   */
  virtual MINT32 timestamp() = 0;

  /**
   * Accessor
   * @return The size of lsm_yuv
   */
  virtual MSize lsm_yuv_size() = 0;

  /**
   * Accessor
   * @return The size of input_yuv/output_yuv
   */
  virtual MSize full_yuv_size() = 0;

 public:
  virtual ~IFaceRelight() {}
};  // class IFaceRelight


/**
 * To achieve the best performance of FR, we need to parallel the processing
 * of FR and capture feature. For example, in the case of AIHDR + FR, we do
 * skinMapCalculate in AIHDR and do relight in LPNR. IFaceRelightContainer
 * helps this requirement.
 */
class IFaceRelightContainer {
 public:
  /**
   * Push IFaceRelight instance into IFaceRelightContainer. User would get the
   * non-zero unique key if the action is OK. User uses the unique key to
   * pop out the instance.
   * @param fr The instance to be push.
   * @return The unique key for popping out the instance.
   */
  static MINT32 push(std::shared_ptr<IFaceRelight> fr);

  /**
   * Pop out the IFaceRelight instance with the unique key.
   * @param key The unique from push.
   * @param fr Would be not nullptr if the pop is OK.
   */
  static MVOID pop(MINT32 key, std::shared_ptr<IFaceRelight> &fr);
};  // class IFaceRelightContainer

struct FaceRelightInfo {
  MINT32 key = 0;
};

};  // namespace FR
};  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_FACERELIGHT_IFACERELIGHT_H_
