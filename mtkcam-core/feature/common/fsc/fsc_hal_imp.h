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

#ifndef FEATURE_COMMON_FSC_FSC_HAL_IMP_H_
#define FEATURE_COMMON_FSC_FSC_HAL_IMP_H_

#include "mtkcam-interfaces/feature/fsc/fsc_hal.h"

#include <memory>

#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3AAssist.h"
#include "mtkcam-interfaces/feature/featurepolicy/db_handler.h"
#include "mtkcam-interfaces/feature/fsc/fsc_ext.h"
#include "mtkcam-interfaces/utils/sys/IFileCache.h"
#include "mtkcam-core/aaa/peripheralcontroller/include/IPeripheralController.h"

class MTKFSC;

/*******************************************************************************
 *
 ********************************************************************************/
namespace NSCam {
namespace FSC {

class FSCHalImp : public FSCHal {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Implementations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  explicit FSCHalImp(MUINT32 sensorId);
  virtual ~FSCHalImp();

 private:
  virtual MINT32 Init(MSize sensorSize);
  virtual MINT32 Uninit();
  virtual MINT32 getAFInitParams();
  virtual MINT32 processResult(NSCam::MRect crop,
                               const NSCam::IMetadata& inAPP,
                               const NSCam::IMetadata& inHal,
                               const NSCam::IMetadata& outApp,
                               MINT32 const frameNum,
                               NSCam::MSize const rrzSize,
                               MINT64 timestamp,
                               NSCam::IMetadata* outHal);
  MVOID updateAF(MINT32 frameNum);
  MVOID parseEisDB(MUINT32 sensorId, MINT32& sampleNum);
  MVOID createDumpFile();
  MVOID dumpNdd(const NSCam::IMetadata& inHal,
                const FSC_CROPPING_DATA_STRUCT& fscData);
  MVOID processOdt(const MINT32& frameNum,
                       FSC_CROPPING_DATA_STRUCT& fscData);

  // common
  const MUINT32 mSensorId;
  MINT32 mDebugLevel;
  static MINT32 mEnableTrace;
  // AF
  std::shared_ptr<mtk::hal3a::IHal3AAssist> m3AHal;
  MBOOL mFirstFrame;
  mtk::hal3a::mtk_hal3a_af_info mDacInit;
  MINT32 mlastTargetDAC;
  // AF dump file
  std::shared_ptr<NSCam::IFileCache> mpFSCInitFp;
  std::shared_ptr<NSCam::IFileCache> mpAFEventFp;
  std::shared_ptr<NSCam::IFileCache> mpFSCQueryFp;
  std::shared_ptr<NSCam::IFileCache> mpWarpResultFp;
  // NDD
  typedef float fsc_out_t;
  const size_t FSC_OUT_NUM = 5;
  // FSC provider
  MTKFSC* mpFSCProvider;
  MSize mSensorSize;
  MINT32 mlastestExpTime;
  MINT32 mlatestReadoutTime;
  // DB
  NSCam::FeaturePolicy::DBHandler* mDBHandler = NULL;
  // Sensor Hal
  NSCam::IHalSensorList* mpHalSensorList = NULL;
  // Peripheral Controller
  std::shared_ptr<mtk::hal3a::IPeripheralController> mpPeripheralCtrl;
};

};  // namespace FSC
};  // namespace NSCam

#endif  // FEATURE_COMMON_FSC_FSC_HAL_IMP_H_
