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
 * MediaTek Inc. (C) 2020. All rights reserved.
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
 * ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 * PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 * ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 * PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */

#ifndef UTILS_TUNINGUTILS_NDD_INC_NDD_AUTOGEN_H_
#define UTILS_TUNINGUTILS_NDD_INC_NDD_AUTOGEN_H_

#include <mtkcam-interfaces/utils/ndd/ndd_autogen_def.h>
#include <string>
#include <unordered_map>

#define INVALID_VALUE (-1)

using std::string;
using std::unordered_map;

namespace NSCam {
namespace TuningUtils {

class NddAutoGenExcel2C {
 public:
  static NddAutoGenExcel2C* getInstance() {
    static NddAutoGenExcel2C instance;
    return &instance;
  }

  NddAutoGenExcel2C(NddAutoGenExcel2C const&) = delete;
  void operator=(NddAutoGenExcel2C const&) = delete;

  unordered_map<eModule, string> mapModule;
  unordered_map<eCategory, string> mapCategory;
  unordered_map<eSensorId, string> mapSensorId;
  unordered_map<eSensorFeatureMode, string> mapSensorFeatureMode;
  unordered_map<eSensorExp, string> mapSensorExp;
  unordered_map<eExpOdr, string> mapExpOdr;
  unordered_map<eDualCamId, string> mapDualCamId;
  unordered_map<eCoreEngineInfo, string> mapCoreEngineInfo;
  unordered_map<string, string(NddAutoGenExcel2C::*)(NddData&)> convert_names;

 private:
  NddAutoGenExcel2C();
  void Init_Module_Part1();
  void Init_Module_Part2();
  void Init_Argument();
  void Init_Convert();
  string ConvertNameRule_Platform(NddData& data);
  string ConvertNameRule_Prefix(NddData& data);
  string ConvertNameRule_SensorId(NddData& data);
  string ConvertNameRule_SensorMode(NddData& data);
  string ConvertNameRule_Stage(NddData& data);
  string ConvertNameRule_Feature(NddData& data);
  string ConvertNameRule_Action(NddData& data);
  string ConvertNameRule_CustomFeature(NddData& data);
  string ConvertNameRule_SensorFeatureMode(NddData& data);
  string ConvertNameRule_UserStr(NddData& data);
  string ConvertNameRule_Padding(NddData& data);
  string ConvertNameRule_Size(NddData& data);
  string ConvertNameRule_Bit(NddData& data);
  string ConvertNameRule_BayerOrder(NddData& data);
  string ConvertNameRule_Sign(NddData& data);
  string ConvertNameRule_Cell(NddData& data);
  string ConvertNameRule_Port(NddData& data);
  string ConvertNameRule_Plane(NddData& data);
  string ConvertNameRule_Format(NddData& data);
  string ConvertNameRule_Delay(NddData& data);
  string ConvertNameRule_Layer(NddData& data);
  string ConvertNameRule_Batchfid(NddData& data);
  string ConvertNameRule_Tile(NddData& data);
  string ConvertNameRule_SensorExp(NddData& data);
  string ConvertNameRule_ExpOdr(NddData& data);
  string ConvertNameRule_DualCamId(NddData& data);
  string ConvertNameRule_Version(NddData& data);
  string ConvertNameRule_FPRMapSize(NddData& data);
  string ConvertNameRule_SttId(NddData& data);
  string ConvertNameRule_CoreEngineInfo(NddData& data);
  string ConvertNameRule_OnlyBss(NddData& data);
};

}  // namespace TuningUtils
}  // namespace NSCam

#endif  // UTILS_TUNINGUTILS_NDD_INC_NDD_AUTOGEN_H_
