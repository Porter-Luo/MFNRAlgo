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

#include "streaming/iocontrol/test_pipe.h"

#include <mtkcam-core/feature/pputil/LogString.h>

#include <memory>

#include "./test_log.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

const char* toName(const TestNode* node) {
  return node ? node->getName() : "null";
}

TestNode::TestNode(const PPUtil::UserID& id, QueryIO_F func)
  : mID(id)
  , mQueryIO(func) {
  mPool = std::make_shared<TestPool>();
}

const char* TestNode::getName() const {
  return mID.c_str();
}

IODemand TestNode::queryIODemand(const IOReqInfo& reqInfo,
                                 const IODemandHint& hint) {
  IODemand demand = mQueryIO ? (this->*mQueryIO)(reqInfo, hint)
                             : this->QueryIO_default(reqInfo, hint);
  PPUtil::LogString log;
  demand.print(log);
  MY_LOGD("%s: %s", mID.c_str(), log.c_str());

  return demand;
}

IODemand TestNode::QueryIO_default(const IOReqInfo& reqInfo,
                                   const IODemandHint& hint) {
  IODemand demand;
  bool needRun = true;

  if (needRun) {
    NextIO io;
    io.mSrc = SrcDesc(reqInfo.mSensorIDs.mMaster);
    demand.setRun(true);
    demand.add(io, mPool);
  }

  return demand;
}

IODemand TestNode::QueryIO_p2a(const IOReqInfo& reqInfo,
                               const IODemandHint& hint) {
  IODemand demand;
  demand.setRun(true);
  return demand;
}

IODemand TestNode::QueryIO_dual(const IOReqInfo& reqInfo,
                                const IODemandHint& hint) {
  IODemand demand;
  bool needRun = !!reqInfo.mSensorIDs.mSlave;
  if (needRun) {
    demand.setRun(true);
  }
  return demand;
}

IODemand TestNode::QueryIO_tpi(const IOReqInfo& reqInfo,
                               const IODemandHint& hint) {
  IODemand demand;
  bool needRun = true;

  struct {
    PPUtil::UserID mName;
    PPUtil::SENSOR_ID mSensor;
    NextIO_Stream mStream;
  } table[] = {
    { "master", reqInfo.mSensorIDs.mMaster, NextIO_Stream::PREVIEW },
    { "slave", reqInfo.mSensorIDs.mSlave, NextIO_Stream::PREVIEW_2 },
  };

  if (needRun) {
    demand.setRun(true);
    for (const auto& yuv : table) {
      if (yuv.mSensor) {
        NextIO io;
        io.mSrc = SrcDesc(yuv.mSensor);
        io.mStream = yuv.mStream;
        demand.add(io, mPool);
      }
    }
  }
  return demand;
}

IODemand TestNode::QueryIO_wpe(const IOReqInfo& reqInfo,
                               const IODemandHint& hint) {
  IODemand demand;
  bool needRun = true;
  if (needRun) {
    NextIO io;
    io.mSrc = SrcDesc(reqInfo.mSensorIDs.mMaster);
    io.mAttr.mReadOnly = true;
    demand.setRun(true);
    demand.add(io, mPool);
  }
  return demand;
}

TestPipe::TestPipe() {
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
