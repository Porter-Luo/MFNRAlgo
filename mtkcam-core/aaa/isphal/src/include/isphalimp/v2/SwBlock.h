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

#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V2_SWBLOCK_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V2_SWBLOCK_H_
#include <isphalimp/utils/TuningBuffer.h>  // TuningBuffer
#include <IspBlock.h>         // IspBlock

#include <cstdint>     // uint32_t
#include <functional>  // std::function
#include <vector>

namespace mtk {
namespace isphal {
namespace v1 {

class SwBlock : public IspBlock {
 public:  // constructor / destructor
  SwBlock() = default;
  virtual ~SwBlock() = default;

 public:  // copyable & movavle
  SwBlock(const SwBlock&) = default;
  SwBlock(SwBlock&&) = default;
  virtual SwBlock& operator=(const SwBlock&) = default;
  virtual SwBlock& operator=(SwBlock&&) = default;

 public:
  /**
   * SwBlock doesn't support refine functions.
   */
  virtual int addRefine(RefineFunctionV1_0 /* refine */) { return 0; }

  /**
   * Decision a IspBlock status (on/off).
   *  @param ctrl to decision the status
   *  @param 0 indicates to ok, otherwise checks the error code.
   */
  virtual int decision(
      mtk::isphal::v1_0::IspBlockControl* /* ctrl */
  ) {
    return 0;
  }

  /**
   * prepare getNvram for TuningBuffer's content to this IspBlock.
   *  @param provider to get tuning para for this ispblock
   *  @param ctrl is additional information for nvram
   *  @param 0 indicates to ok, otherwise checks the error code.
   */
  virtual int getNvram(mtk::isphal::v1::ITuningDataProvider* /* provider */,
                           mtk::isphal::v1_0::IspBlockControl* /* ctrl */
                           ) {
    return 0;
  }

  /**
   * Since not support refine function, this API was deprecated either.
   *  @note deprecated.
   */
  virtual void clearRefines() {}

  /**
   * Configure the SwBlock.
   */
  virtual int config(const mtk::isphal::v1_0::IspBlockConfig& /* cfg */) {
    return 0;
  }

  /**
   * Since SwBlock doesn't support continuous register layout, this method
   * was deprecated.
   *  @note deprecated.
   */
  virtual uint32_t get(size_t /* idx */) const { return 0xBADC0DE5; }

  /**
   * Copy the current register setting to the TuningBuffer.
   *  @param tuning_buf The TuningBuffer to copy to.
   *  @return 0 indicates to ok, otherwise checks error code.
   */
  virtual int get(mtk::isphal::TuningBuffer* /* tuning_buf */) const {
    return 0;
  }

  /**
   * Since SwBlock doesn't support continuous register layout, this method
   * was deprecated.
   */
  virtual int put(size_t /* idx */, uint32_t /* val */) { return -ENOTSUP; }

  /**
   * Validate ISP block by the given TuningBuffer, and also update the
   * result (including post refines).
   *  @param [in/out] tuning_buf The given Tuning buffer.
   *  @param [in/out] ISP per-frame control structure.
   *  @return 0 for succeed.
   */
  virtual int apply(mtk::isphal::TuningBuffer* /* tuning_buf */,
                    mtk::isphal::v1_0::IspBlockControl* /* ctrl */) {
    return 0;
  }

  /**
   * Send command for V1.0 SwBlock derived classes.
   */
  virtual int sendcmd(mtk::isphal::v1_0::IspBlockCmd /* cmd */,
                      intptr_t /* arg1 */,
                      intptr_t /* arg2 */,
                      size_t arg1_size = sizeof(intptr_t),
                      size_t arg2_size = sizeof(intptr_t)) {
    (void)arg1_size;
    (void)arg2_size;
    return -ENOTSUP;
  }
};

};      // namespace v1
};      // namespace isphal
};      // namespace mtk
#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V2_SWBLOCK_H_
