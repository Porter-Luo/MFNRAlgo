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
 * MediaTek Inc. (C) 2019. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_P2GROUP_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_P2GROUP_H_

#include <p2g/p2gMgr/PrintQ.h>
#include <p2g/p2gMgr/RunCtrl.h>

#include <memory>
#include <vector>

#include "P2Group_type.h"
#include "StreamingFeaturePipeUsage.h"
#include "StreamingFeatureNode.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

using P2G::printQ;

bool isRecordGroup(const SFPUsage& usage, GID gid);
P2G::IP2GMgr::Config toP2GConfig(const SFPUsage& usage, GID gid);
NSImgStream::ImgInitParam toImgInitParam(const SFPUsage& usage, GID gid,
                                         MUINT32 maxInflightReq = 0);
SyncHubPair makeSyncHubPair(unsigned reqNo, bool needGpFence);

class G_NodeBase : virtual public StreamingFeatureNode {
 public:
  G_NodeBase() : StreamingFeatureNode("G_NodeBase") {}

 public:
  MVOID setP2GMgr(const std::shared_ptr<P2G::IP2GMgr>& mgr);
 protected:
  MVOID initGroup(const GID& gid);
  MVOID handleP2GOutData(const RequestPtr& request,
          const std::shared_ptr<P2GOut>& p2gOut);
  P2G::DumpInfo createDumpInfo(const RequestPtr& request) const;

 protected:
  std::shared_ptr<P2G::IP2GMgr> mP2GMgr;
  MUINT32 mTimerIndex = 0;
  GID mGroupID = GID_INVALID;
};

class P2Group {
 public:
  using GNode = G_NodeBase;

 public:
  void init(const SFPUsage& usage, const PPUtil::UserID& name, const GID& gid,
            GNode* p2a, GNode* me, GNode* ds, GNode* dip);
  void uninit();
  P2G::P2GMgrPtr getP2GMgr() const;

 public:
  MBOOL mValid = false;
  PPUtil::UserID mName;
  GID mGID;
  std::shared_ptr<P2G::IP2GMgr> mP2GMgr;
  GNode* mP2A = NULL;
  GNode* mME = NULL;
  GNode* mDS = NULL;
  GNode* mDIP = NULL;
  GNode* mPMDP = NULL;
};

class PathEngineDataInfo {
 public:
  std::vector<LazyImg> mIMG2OLazyImgs;
  std::vector<LazyImg> mIMG3OLazyImgs;
  std::vector<LazyImg> mRestLazyImgs;
};

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_P2GROUP_H_
