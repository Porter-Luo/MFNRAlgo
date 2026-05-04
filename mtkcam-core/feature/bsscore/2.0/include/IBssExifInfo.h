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
 * MediaTek Inc. (C) 2018. All rights reserved.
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

#ifndef FEATURE_BSSCORE_2_0_INCLUDE_IBSSEXIFINFO_H_
#define FEATURE_BSSCORE_2_0_INCLUDE_IBSSEXIFINFO_H_

#include <libBSSwrapper.h>
#include <mtkcam-core/feature/featurePipe/CaptureTuningProvider.h>
#include <mtkcam-core/feature/featurePipe/CapturePerfCtrler.h>
#include <mtkcam-interfaces/feature/bsscore/IBssCore.h>
#include <mtkcam-interfaces/utils/ScenarioRecorder/IScenarioRecorder.h>
#include <mtkcam-interfaces/utils/ScenarioRecorder/ScenarioRecorderDef.h>
#include <mtkcam-interfaces/utils/hw/IBssContainer.h>
#include <mtkcam-interfaces/utils/hw/IFDContainer.h>
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>

#include <map>
#include <memory>
#include <vector>

#include "BasicModule/auto/isp/isp_db_Type.h"


namespace BSScore {

class IBssExifInfo {
 public:
  /* interfaces */
  static std::shared_ptr<IBssExifInfo> createInstance();

  virtual MVOID collectPreBssExifData(
                              const std::vector<RequestPtr>& rvReadyRequests,
                              const IBSS_PARAM_STRUCT& p,
                              const IBSS_INPUT_DATA_G& in,
                              std::map<MINT32, MINT32> &exifData) = 0;

  virtual MVOID collectPostBssExifData(const std::vector<MINT32>& vNewIndex,
                                      std::map<MINT32, MINT32> &exifData) = 0;

 protected:
  virtual ~IBssExifInfo() = default;
};  // class IBssExifInfo

}  // namespace BSScore

#endif  // FEATURE_BSSCORE_2_0_INCLUDE_IBSSEXIFINFO_H_
