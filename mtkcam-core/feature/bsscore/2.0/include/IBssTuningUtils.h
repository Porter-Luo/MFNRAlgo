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

#ifndef FEATURE_BSSCORE_2_0_INCLUDE_IBSSTUNINGUTILS_H_
#define FEATURE_BSSCORE_2_0_INCLUDE_IBSSTUNINGUTILS_H_

#include <libBSSwrapper.h>
#include <mtkcam-core/feature/featurePipe/CaptureTuningProvider.h>
#include <mtkcam-core/feature/featurePipe/CapturePerfCtrler.h>
#include <mtkcam-interfaces/feature/bsscore/IBssCore.h>
#include <mtkcam-interfaces/utils/ScenarioRecorder/IScenarioRecorder.h>
#include <mtkcam-interfaces/utils/ScenarioRecorder/ScenarioRecorderDef.h>
#include <mtkcam-interfaces/utils/hw/IBssContainer.h>
#include <mtkcam-interfaces/utils/hw/IFDContainer.h>
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include <mtkcam-interfaces/utils/std/Misc.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <BasicModule/auto/isp/isp_db_Type.h>

#include <map>
#include <memory>
#include <vector>

using NSCam::TuningUtils::eModule;  // IOnDeviceTuning.h
using NSCam::TuningUtils::IOdtUtils;  // IOnDeviceTuning.h
using NSIspTuning::EStage_T;
using NSCam::TuningUtils::scenariorecorder::ExecResultInput;


namespace BSScore {

class IBssTuningUtils {
 public:
  /* interfaces */
  static std::shared_ptr<IBssTuningUtils> createInstance(MINT32 SensorIndex,
                                    BssMode bssMode = BssMode_Normal);

  virtual MVOID dumpBssInputData2File(RequestPtr& firstRequest,
                              IBSS_PARAM_STRUCT& bss_param,
                              IBSS_INPUT_DATA_G& bss_input,
                              IBSS_OUTPUT_DATA& bssOutData,
                              std::shared_ptr<isp_bss_Param> dbParam,
                              std::vector<RequestPtr>& doBssRequests,
                              IBss* pIBss) = 0;

  virtual MVOID setMainReqInfo(int reqNo) = 0;

  virtual MVOID hackReqNoForNDD(int &requestNo) = 0;;

  virtual MBOOL loadBinaryFromOdt(void* buf,
                          size_t size,
                          EStage_T stage,
                          eModule port,
                          const char* port_name,
                          int index = 0) = 0;

  virtual MBOOL readFromBinary(
      const char* filepath, char* buf, size_t size) = 0;

  virtual MBOOL loadImageFromOdt(mcam::IImageBuffer* pOdtBuf,
                                  EStage_T stage,
                                  eModule port,
                                  int index) = 0;

  virtual MVOID setScenarioInfo(NSCam::IMetadata* pHalMeta,
                        ExecResultInput& execResult) = 0;

  virtual MVOID writeTuningLog(const std::vector<RequestPtr> &doBssRequests,
                              const IBSS_OUTPUT_DATA &bssOutData,
                              int frameNumToSkip,
                              const std::vector<MINT32> &vNewOrdering,
                              NSCam::IMetadata* pHalMeta,
                              std::chrono::milliseconds duration) = 0;

  virtual MVOID generateNDDHintFromMetadata(
                            NSCam::TuningUtils::FILE_DUMP_NAMING_HINT& hint,
                            const NSCam::IMetadata* pMetadata) = 0;

  virtual MBOOL queryIsOdt() = 0;

 protected:
  virtual ~IBssTuningUtils() = default;
};  // class IBssTuningUtils

}  // namespace BSScore

#endif  // FEATURE_BSSCORE_2_0_INCLUDE_IBSSTUNINGUTILS_H_
