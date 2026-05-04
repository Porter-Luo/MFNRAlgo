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
#ifndef FEATURE_BSSCORE_2_0_BSSCORE_H_
#define FEATURE_BSSCORE_2_0_BSSCORE_H_

#include <libBSSwrapper.h>
#include <mtkcam-core/feature/bsscore/2.0/include/IBssExifInfo.h>
#include <mtkcam-core/feature/bsscore/2.0/include/IBssInputHelper.h>
#include <mtkcam-core/feature/bsscore/2.0/include/IBssTuningUtils.h>
#include <mtkcam-core/feature/featurePipe/CaptureTuningProvider.h>
#include <mtkcam-core/feature/featurePipe/CapturePerfCtrler.h>
#include <mtkcam-interfaces/feature/bsscore/IBssCore.h>
#include <mtkcam-interfaces/utils/ScenarioRecorder/IScenarioRecorder.h>
#include <mtkcam-interfaces/utils/ScenarioRecorder/ScenarioRecorderDef.h>
#include <mtkcam-interfaces/utils/hw/IBssContainer.h>
#include <mtkcam-interfaces/utils/hw/IFDContainer.h>
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>
#include <BasicModule/auto/isp/isp_db_Type.h>

#include <map>
#include <memory>
#include <vector>

using NSCam::TuningUtils::eModule;
using NSCam::TuningUtils::IOdtUtils;
using NSIspTuning::EStage_T;
using CapturePerfCtrler =
    NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CapturePerfCtrler;


namespace BSScore {

class BssCore : public IBssCore {
 public:
  BssCore();
  ~BssCore();
  MVOID Init(MINT32 SensorIndex);
  MBOOL doBss(std::vector<RequestPtr>& rvReadyRequests,
              std::vector<MUINT32>& BSSOrder,
              int& frameNumToSkip);
  const std::map<MINT32, MINT32>& getExifDataMap();

  MUINT32 getZipOutSize(mcam::IImageBuffer* input, NSCam::IMetadata* pHalMeta);
  MVOID doZip(mcam::IImageBuffer* input,
              mcam::IImageBuffer* output,
              MUINT32 ImgOutSize,
              NSCam::IMetadata* pHalMeta,
              MBOOL isFirst);

 private:
  MBOOL restoreResult(std::vector<RequestPtr>& rvReadyRequests,
                      std::vector<MUINT32>& BSSOrder,
                      int& frameNumToSkip,
                      BSS_DATATYPE* bssData = nullptr);
  MBOOL executeBss(std::vector<RequestPtr>& rvReadyRequests,
                   std::vector<MUINT32>& BSSOrder,
                   int& frameNumToSkip);

  /* common */
  MVOID prepareRequests(std::vector<RequestPtr>& rvReadyRequests,
                        std::vector<RequestPtr> &doBssRequests,
                        vector<int> &doBssIndex,
                        vector<int> &noBssIndex);
  int updateDroppedFrameNum(int frameNumToSkip,
                            NSCam::IMetadata* pInHalMeta,
                            MINT32 doBssRequestsNum);
  MVOID postPrepareRequests(const std::vector<RequestPtr>& rvReadyRequests,
                            const IBSS_OUTPUT_DATA& bssOutData,
                            const std::vector<int> &doBssIndex,
                            const std::vector<int> &noBssIndex,
                            const std::vector<RequestPtr> &doBssRequests,
                            std::vector<MINT32> &vNewOrdering,
                            std::vector<MUINT32>& BSSOrder);

  /* For executeBss() */
  MVOID updateBssProcInfo(NSCam::IMetadata* pHalMeta,
                          NSCam::IMetadata* pAppMeta,
                          IBSS_PARAM_STRUCT& p,
                          MINT32 frameNum);
  MVOID updateBssIOInfo(mcam::IImageBuffer* pBuf,
                        IBSS_INPUT_DATA_G& bss_input) const;
  MBOOL getForceBss(void* param_addr, size_t param_size) const;
  MVOID storeDataToBssContainer(
        const std::vector<RequestPtr>& rvReadyRequests,
        const IBSS_OUTPUT_DATA& bss_output,
        IBSS_PARAM_STRUCT& bss_param,
        IBSS_INPUT_DATA_G& bss_input);

  MVOID handleAihdr(std::vector<RequestPtr>& rvReadyRequests);

 private:
  MINT32 mSensorIndex;
  MINT32 mDebugLevel;
  MINT32 mMfnrQueryIndex;
  MINT32 mMfnrDecisionIso;
  MINT32 mDebugDump;
  MINT32 mEnableBSSOrdering;
  MINT32 mDebugDrop;
  MINT32 mDebugLoadIn;
  MINT32 mEnableZipwithBss;
  std::map<MINT32, MINT32> mExifData;
  ZipOutData mZipData;
  std::vector<NSCam::IMetadata::Memory> mvZipMemory;
  MBOOL mIsDownSample;
  std::shared_ptr<isp_bss_Param> mDbParam;
  BSS_DATATYPE* mpBssData = nullptr;
  std::shared_ptr<CapturePerfCtrler> mPerfCtrler;
  BssMode mbssMode;
  std::shared_ptr<BSScore::IBssTuningUtils> mbssTuningUtils;
};  // class BssCore

}  // namespace BSScore

#endif  // FEATURE_BSSCORE_2_0_BSSCORE_H_
