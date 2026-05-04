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
#include <string>
#include <utility>
#include <vector>

#include "./StereoTuningProviderUT.h"

#define MY_LOGD(fmt, arg...) printf("[D][%s]" fmt "\n", __func__, ##arg)
#define MY_LOGI(fmt, arg...) printf("[I][%s]" fmt "\n", __func__, ##arg)
#define MY_LOGW(fmt, arg...) \
  printf("[W][%s] WRN(%5d):" fmt "\n", __func__, __LINE__, ##arg)
#define MY_LOGE(fmt, arg...) \
  printf("[E][%s] %s ERROR(%5d):" fmt "\n", __func__, __FILE__, __LINE__, ##arg)

class SW_GF_UT : public StereoTuningProviderUTBase {
 public:
  SW_GF_UT() : StereoTuningProviderUTBase() { init(); }

  virtual ~SW_GF_UT() {}

  virtual ENUM_STEREO_RATIO getImageRatio() { return eRatio_4_3; }
  virtual MUINT32 getLogicalDeviceID() { return 3; }
  virtual MINT32 getStereoFeatureMode() {
    return (NSCam::v1::Stereo::E_STEREO_FEATURE_VSDOF |
            NSCam::v1::Stereo::E_STEREO_FEATURE_MTK_DEPTHMAP);
  }
};

TEST_F(SW_GF_UT, TEST) {
  MUINT32 coreNumber = 0;
  GF_TUNING_T clearTable;
  GF_TUNING_T dispCtrlPoints;
  GF_TUNING_T blurGainTable;
  std::vector<std::pair<std::string, int>> tuningParamsList;

  StereoHAL::ENUM_STEREO_SCENARIO scenarios[] = {
      StereoHAL::eSTEREO_SCENARIO_PREVIEW, StereoHAL::eSTEREO_SCENARIO_RECORD,
      StereoHAL::eSTEREO_SCENARIO_CAPTURE};

  MY_LOGD("======== SW GF Parameters ========");
  for (auto scenario : scenarios) {
    if (StereoHAL::StereoTuningProvider::getGFTuningInfo(
            &coreNumber, &clearTable, &dispCtrlPoints, &blurGainTable,
            &tuningParamsList, scenario)) {
      MY_LOGD("Scenario: %s", SCENARIO_NAMES[scenario]);
      MY_LOGD("CoreNumber: %d", coreNumber);

      std::ostringstream ossClearTbl;
      for (auto v : clearTable) {
        ossClearTbl << v << " ";
      }
      MY_LOGD("Clear Table: %s", ossClearTbl.str().c_str());

      std::ostringstream ossDispCtrlPts;
      for (auto v : dispCtrlPoints) {
        ossDispCtrlPts << v << " ";
      }
      MY_LOGD("dispCtrlPoints: %s", ossDispCtrlPts.str().c_str());

      std::ostringstream ossBlurGainTble;
      for (auto v : blurGainTable) {
        ossBlurGainTble << v << " ";
      }
      MY_LOGD("blurGainTable: %s", ossBlurGainTble.str().c_str());

      for (auto& param : tuningParamsList) {
        MY_LOGD("\"%s\": %d", param.first.c_str(), param.second);
      }
    } else {
      MY_LOGD("Cannot get tuning result for scenario %s",
              SCENARIO_NAMES[scenario]);
    }

    MY_LOGD("===================================");
  }
}
