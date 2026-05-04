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
/* MediaTek Inc. (C) 2010. All rights reserved.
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

/*******************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 *AND AGREES THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK
 *SOFTWARE") RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO
 *BUYER ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 *WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 *WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 *NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 *RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED
 *IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK ONLY TO
 *SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 *SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 *REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK
 *FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 *WITH THE LAWS OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ******************************************************************************/
#ifndef INCLUDE_MTKCAM_CORE_FEATURE_VSDOF_PROVIDERS_TUNING_PROVIDER_STEREO_TUNING_PROVIDER_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_VSDOF_PROVIDERS_TUNING_PROVIDER_STEREO_TUNING_PROVIDER_H_

#include <camera_v4l2_dpe_isp7.h>

#include "mtkcam-core/feature/vsdof/providers/tuning_provider/stereo_tuning_keys.h"
#include "mtkcam-core/feature/vsdof/providers/tuning_provider/stereo_tuning_common.h"
#include "mtkcam-core/hw/imgstream/IImgStreamDef.h"  // FEInfo & FMInfo

namespace StereoHAL {

class StereoTuningProvider {
 public:
  //=========================================================
  //      Hardware tunings
  //=========================================================

  /**
   * \brief Get tuning info of DPE
   * \details If user set debug.STEREO.tuning.dpe to 1,
   *          we will dump tuning parameters to /sdcard/tuning/dpe_params in
   * JSON format. User can edit this file to change tuning parameter and take
   * effect in runtime.
   *
   * \param tuningBuffer Tuning parameters will be saved in the buffer
   * \param eScenario Current scenario, default is capture
   * \return true if success
   */
  static bool getDPETuningInfo(DPE_Config* tuningBuffer,
                               StereoHAL::ENUM_STEREO_SCENARIO eScenario =
                                   StereoHAL::eSTEREO_SCENARIO_PREVIEW);

  /**
   * \brief Get tuning info of FM
   *
   * \param direction FM direction, left to right or right to left.
   *                  Note that sensor relative position may affect the result
   * \param fmInfo Output FM tuning info
   * \return true if success
   */
  static bool getFMTuningInfo(ENUM_FM_DIRECTION direction,
                              NSCam::NSImgStream::FMInfo& fmInfo);

  /**
   * \brief Get tuning info of FE
   *
   * \param feInfo Tuning info will be saved here
   * \param BLOCK_SIZE FE block size, we support block size of 8 and 16 now
   * \param sensor eSTEREO_SENSOR_MAIN1 or eSTEREO_SENSOR_MAIN2
   *
   * \return true if success
   * \see StereoSettingProvider::fefmBlockSize
   */
  static bool getFETuningInfo(NSCam::NSImgStream::FEInfo& feInfo,
                              const int BLOCK_SIZE,
                              ENUM_STEREO_SENSOR sensor);

  /**
   * \brief Get tuning info of Bokeh
   *
   * \param tuningBuffer Ouptut of tuning buffer.
   *                     type: mtk_img_uapi_regmap_raw_cnr
   * \param eBokehStrength Strength of bokeh
   *
   * \return true if success, false if failed or the platform does not support
   */
  static bool getBokehTuningInfo(
      void* tuningBuffer,
      ENUM_BOKEH_STRENGTH eBokehStrength = E_BOKEH_STRENGTH_NORMAL);

  //=========================================================
  //      Software tunings
  //=========================================================
  /**
   * \brief Get GF tunings
   *
   * \param coreNumber Core number
   * \param tuningTable The count of element in the table
   * \param dispCtrlPoints Ctrl points
   * \param blurGainTable Blur gain table
   * \param tuningParams key-value of tuning parameters
   * \param scenario Scenario to query
   *
   * \return true if success
   */
  static bool getGFTuningInfo(MUINT32& coreNumber,
                              GF_TUNING_T& tuningTable,
                              GF_TUNING_T& dispCtrlPoints,
                              GF_TUNING_T& blurGainTable,
                              TUNING_PAIR_LIST_T& tuningParams,
                              ENUM_STEREO_SCENARIO eScenario);

  /**
   * \brief Get re-mapped DoF value for algo from DoF level of AP
   *
   * \param dofLevel DoF of AP
   * \param eScenario query scenario
   *
   * \return Re-mapped DoF value for algo from DoF level of AP
   */
  static MUINT32 getGFDoFValue(const MUINT32 dofLevel,
                               ENUM_STEREO_SCENARIO eScenario);

  /**
   * \brief Get N3D tuning params
   *
   * \param scenario Scenario to get
   * \param maskMargin Margin of mask
   * \param tuningParams Other tuning params
   * \return true if success
   */
  static bool getN3DTuningInfo(ENUM_STEREO_SCENARIO scenario,
                               TUNING_PAIR_LIST_T& tuningParams);

  /**
   * \brief Get N3D mask margin
   *
   * \param scenario Scenario to get
   * \param maskMargin Margin of mask
   *
   * \return true if success
   */
  static bool getN3DMaskMargin(ENUM_STEREO_SCENARIO scenario,
                               StereoImageMargin& maskMargin);

  /**
   * \brief Get PS tunings
   *
   * \param scenario Scenario to get
   * \param tuningParams key-value of tuning parameters
   *
   * \return true if success
   */
  static bool getPSTuningInfo(const ENUM_STEREO_SCENARIO& scenario,
                              TUNING_PAIR_LIST_T& tuningParams);

  /**
   * \brief Get Video AIDepth tunings
   *
   * \param coreNumber Core number
   * \param tuningParams key-value of tuning parameters
   *
   * \return true if success
   */
  static bool getVideoAIDepthTuningInfo(MUINT32& coreNumber,
                                        TUNING_PAIR_LIST_T& tuningParams);
};

}  // namespace StereoHAL

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_VSDOF_PROVIDERS_TUNING_PROVIDER_STEREO_TUNING_PROVIDER_H_
