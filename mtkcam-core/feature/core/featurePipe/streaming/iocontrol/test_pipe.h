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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_IOCONTROL_TEST_PIPE_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_IOCONTROL_TEST_PIPE_H_

#include <mtkcam-core/feature/pputil/UserID_type.h>

#include <memory>

#include "./NextIO.h"
#include "./test_pool.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

#define TestNode StreamingFeatureNode
const char* toName(const TestNode*);

class TestNode {
 public:
  using QueryIO_F = IODemand (TestNode::*)(const IOReqInfo&,
                                           const IODemandHint&);

 public:
  explicit TestNode(const PPUtil::UserID& id, QueryIO_F func = NULL);
  const char* getName() const;

  IODemand queryIODemand(const IOReqInfo& reqInfo, const IODemandHint& hint);

 public:
  IODemand QueryIO_default(const IOReqInfo& reqInfo, const IODemandHint& hint);
  IODemand QueryIO_p2a(const IOReqInfo& reqInfo, const IODemandHint& hint);
  IODemand QueryIO_dual(const IOReqInfo& reqInfo, const IODemandHint& hint);
  IODemand QueryIO_tpi(const IOReqInfo& reqInfo, const IODemandHint& hint);
  IODemand QueryIO_wpe(const IOReqInfo& reqInfo, const IODemandHint& hint);

 private:
  PPUtil::UserID mID;
  QueryIO_F mQueryIO = NULL;
  std::shared_ptr<IBufferPool> mPool;
};

class TestPipe {
 public:
  TestPipe();

 public:
  TestNode root =       TestNode("root");
  TestNode p2a =        TestNode("p2a", &TestNode::QueryIO_p2a);
  TestNode p2a_p =      TestNode("p2a_p", &TestNode::QueryIO_p2a);
  TestNode p2a_r =      TestNode("p2a_r", &TestNode::QueryIO_p2a);
  TestNode p2a_m =      TestNode("p2a_m", &TestNode::QueryIO_p2a);
  TestNode p2a_s =      TestNode("p2a_s", &TestNode::QueryIO_p2a);
  TestNode p2a_1 =      TestNode("p2a_1", &TestNode::QueryIO_p2a);
  TestNode p2a_2 =      TestNode("p2a_2", &TestNode::QueryIO_p2a);
  TestNode p2sm =       TestNode("p2sm");
  TestNode depth =      TestNode("depth");
  TestNode sat =        TestNode("sat");
  TestNode tpi =        TestNode("tpi", &TestNode::QueryIO_tpi);
  TestNode tpi_p =      TestNode("tpi_p", &TestNode::QueryIO_tpi);
  TestNode tpi_r =      TestNode("tpi_r", &TestNode::QueryIO_tpi);
  TestNode vmdp =       TestNode("vmdp");
  TestNode vmdp_p =     TestNode("vmdp_p");
  TestNode vmdp_r =     TestNode("vmdp_r");
  TestNode warp_p =     TestNode("warp_p", &TestNode::QueryIO_wpe);
  TestNode warp_r =     TestNode("warp_r", &TestNode::QueryIO_wpe);

  TestNode p2a_merge =  TestNode("merge");
};

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_IOCONTROL_TEST_PIPE_H_
