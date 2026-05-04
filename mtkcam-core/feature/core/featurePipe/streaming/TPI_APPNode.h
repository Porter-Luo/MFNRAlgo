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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_TPI_APPNODE_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_TPI_APPNODE_H_

#include "StreamingFeatureNode.h"
#include <mutex>
#include <string>
#include <unordered_map>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

class TPI_APPNode : public StreamingFeatureNode {
 public:
  TPI_APPNode(const char* name, SFN_HINT type);
  virtual ~TPI_APPNode();
  MVOID setTPIMgr(TPIMgr *tpiMgr);

 public:
  virtual MBOOL onData(DataID id, const TPIAPPData &request);
  virtual IODemand queryIODemand(const IOReqInfo& reqInfo,
                                  const IODemandHint& hint);

 protected:
  virtual MBOOL onInit();
  virtual MBOOL onUninit();
  virtual MBOOL onNodeStart();
  virtual MBOOL onNodeStop();
  virtual void processEnque(uint32_t index);
  void _processEnque(uint32_t index);

 private:
  MBOOL onDataDisp(DataID id, const TPIAPPData &request);
  MBOOL onDataRec(DataID id, const TPIAPPData &request);
  //
  MBOOL initPlugin();
  MBOOL uninitPlugin();
  MVOID prepareBufferPool();
  MBOOL process(const RequestPtr &request, const TPIAPPData &data);
  MVOID dumpLog(const RequestPtr &request, TPI_Meta meta[],
                unsigned metaCount, TPI_Image img[], unsigned imgCount);
  MVOID addRequestMsg(const RequestPtr &request,
                      FeaturePipeParam::MSG_TYPE msg);
  FeaturePipeParam::MSG_TYPE popRequestMsg(const RequestPtr &request);
  //

 private:
  MBOOL mEnable = MFALSE;
  MBOOL mSupportVssToneMapping = MTRUE;
  TPIUsage mTPIUsage;
  TPIO mTPINodeIO;
  TPIMgr *mTPIMgr = NULL;
  MUINT8 mTimerIndex;
  std::mutex mMutex;
  std::unordered_map<MUINT32, FeaturePipeParam::MSG_TYPE> mRequestMsgMap;
  std::string mNodeName;
  SFN_HINT mSFNHint = SFN_HINT::NONE;
  DataQueue<TPIAPPData> mRequestsQueue;
};

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_TPI_APPNODE_H_
