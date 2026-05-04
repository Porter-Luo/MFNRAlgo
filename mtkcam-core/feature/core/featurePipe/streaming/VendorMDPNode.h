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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_VENDORMDPNODE_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_VENDORMDPNODE_H_

#include <memory>
#include <vector>

#include "MDPWrapper.h"
#include "StreamingFeatureNode.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

class VendorMDPNode : public StreamingFeatureNode,
                      public ISyncCtrlObserver {
 public:
  VendorMDPNode(const char* name, SFN_HINT typeHint);
  virtual ~VendorMDPNode();

 public:
  virtual MBOOL onData(DataID id, const VMDPReqData& data);
  virtual MBOOL onData(DataID id, const DualBasicImgData& data);
  virtual IODemand queryIODemand(const IOReqInfo& reqInfo,
                                 const IODemandHint& hint);
  virtual MBOOL queryHasHWAbility() const;
  MVOID setSyncCtrlWait(const std::shared_ptr<ISyncCtrl>& syncCtrl);
  MVOID setSyncCtrlSignal(const std::shared_ptr<ISyncCtrl>& syncCtrl);

 public:
  MVOID syncCtrlUpdate();

 protected:
  virtual MBOOL onInit();
  virtual MBOOL onUninit();
  virtual MBOOL onNodeStart();
  virtual MBOOL onNodeStop();
  virtual void processEnque(uint32_t index);
  void _processEnque(uint32_t index);

 private:
  MVOID setTimerIndex();
  SFN_TYPE::SFN_VALUE getSFNType();
  MBOOL processVendorMDP(const RequestPtr& request,
                         const VMDPReq& mdpReq,
                         uint32_t index);
  MBOOL processGeneralMDP(const RequestPtr& request,
                          const DualBasicImg& dualImg,
                          BasicImg& nextFullImg,
                          TPIAPPRes& tpiAppRes,
                          ImgBuffer& asyncImg,
                          IOReq& ioReq,
                          const TSQRecInfo& tsqRecInfo);
  MBOOL processMDP(const char* name,
                   const RequestPtr& request,
                   const BasicImg& fullImg,
                   MDPWrapper::PPIO_OUTPUT_ARRAY& outputs,
                   MUINT32 cycleMs);
  MVOID handleResultData(const RequestPtr& request,
                         const VMDPReq& mdpReq,
                         const BasicImg& nextFullImg,
                         const TPIAPPRes& tpiAppRes);
  MVOID dumpAdditionalInfo(IPrinter& printer) const override;
  MVOID dropRecord(const RequestPtr& request);
  MDPWrapper::PPIO_OUTPUT_ARRAY prepareMasterMDPOut(
      const RequestPtr& request,
      const BasicImg& fullImg,
      BasicImg& nextFullImg,
      TPIAPPRes& tpiAppRes,
      ImgBuffer& asyncImg,
      IOReq& ioReq,
      const TSQRecInfo& tsqRecInfo);
  MDPWrapper::PPIO_OUTPUT_ARRAY prepareSlaveMDPOut(const RequestPtr& request,
                                                   const BasicImg& fullImg,
                                                   IOReq& ioReq);
  MVOID refineCrop(const RequestPtr& request,
                   const BasicImg& fullImg,
                   PPIO& out);
  MVOID overrideTSQRecInfo(const BasicImg& fullImg,
                           const TSQRecInfo& tsqRecInfo,
                           PPIO& out);
  MUINT32 getMaxMDPCycleTimeMs(const RequestPtr& request,
                               MUINT32 masterOuts,
                               MUINT32 slaveOuts);
  void prepareTccso(PPIO& ppio, NextIOList& list);
  void prepareTccso(PPIO& ppio, NextIO& io);
  void prepareTPIAPPImg(BasicImg& img, const PPIO& ppio);

 private:
  SFN_HINT mSFNHint = SFN_HINT::NONE;
  SFN_TYPE mSFNType;
  MUINT32 mTimerIndex = 0;
  DataQueue<VMDPReqData> mData;
  DataQueue<SyncCtrlData> mSyncCtrlDatas;
  MDPWrapper mMDP;
  MUINT32 mNumMDPPort = 1;
  MUINT32 mForceExpectMS = 0;
  FeaturePipeParam::MSG_TYPE mDoneMsg = FeaturePipeParam::MSG_INVALID;
  const char* mLog = "";
  std::shared_ptr<ISyncCtrl> mSyncCtrlWait;
  std::shared_ptr<ISyncCtrl> mSyncCtrlSignal;
  MUINT32 mWaitFrame = 0;

  std::mutex mLock;
  std::vector<MUINT32> mPendingRequestNum;
};

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_VENDORMDPNODE_H_
