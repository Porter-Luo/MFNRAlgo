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

#ifndef INCLUDE_MTKCAM_CORE_HW_IMGSTREAM_CDEFS_IMGSYS_CONTROL_META_COMMON_H_
#define INCLUDE_MTKCAM_CORE_HW_IMGSTREAM_CDEFS_IMGSYS_CONTROL_META_COMMON_H_

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#ifdef __cplusplus
#include <sstream>
#include <string>
#endif


struct imgsys_control_meta_common {
  /****************************************************************************
   * Skip APIs
   *
   * isCtrlCache  isByScenario  tuning meta content       Driver
   *      0        don't care       changed           run config flow
   *      1           1             no change         run skip flow
   *      1           0             changed           run partial skip flow
   ****************************************************************************/
  struct {
    /**
     * 0: Not cached.
     * 1: Cached.
     *
     * NOTES
     * (1) This field is decided and reported by users (i.e. middleware).
     * (2) This field depends on # of DMA ports, size of DMA ports,
     *     crop settings, fps, sensor mode, and so on.
     */
    uint8_t     isCtrlCache;

    /**
     * This field indicates whether this frame (MCNR stage) is By Scenario
     * or not.
     *
     * 0: It's not BS (not by-scenario) case.
     * 1: It's BS (by-scenario) case, so that we could skip tuning meta.
     * X: "don't care" if isCtrlCache == 0.
     *
     * NOTES
     * (1) "By Scenario" is defined and (usually) reported by ISP HAL.
     */
    uint8_t     isByScenario;
    /**
     * This field indicates which sensor of this frame (MCNR stage) used.
     * value:  0 / 1 / 2 / 3
     *
     * NOTES
     * (1) Only MCNR user fill this field and only by scenario skip
     *     use sensor index as factor so that put sensorIndex into
     *     skip structure.
     *     If there is another flow will determine sensor index
     *     in the future, should move it out the skip structure
     *     and ask all possible user to fill this field.
     */
    uint8_t     sensorIndex;
  } skip;

  struct {
    /**
     * 0: Not Sequentially enqueued.
     * 1: Sequentially enqueued.
     */
    uint8_t     enqueSequentially;
  } mcnr;

  /****************************************************************************
   *
   ****************************************************************************/
};

#ifdef __cplusplus
static_assert(std::is_standard_layout<imgsys_control_meta_common>::value);
#endif

#ifdef __cplusplus
static inline std::string toString(const imgsys_control_meta_common& o) {
  std::ostringstream oss;
  oss << '{';
  oss << " .skip={"
      << " .isCtrlCache=" << o.skip.isCtrlCache
      << " .isBS=" << o.skip.isByScenario
      << " .sensorIndex=" << o.skip.sensorIndex
      << " }";
  oss << " .mcnr={"
      << " .enqueSequentially=" << o.mcnr.enqueSequentially
      << " }";
  oss << " }";
  return oss.str();
}
#endif


#endif  // INCLUDE_MTKCAM_CORE_HW_IMGSTREAM_CDEFS_IMGSYS_CONTROL_META_COMMON_H_
