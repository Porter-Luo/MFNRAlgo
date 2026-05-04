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

#include <mtkcam-core/feature/pputil/LogString.h>

#include "./test_log.h"
#include "./test_pipe.h"
#include "./NextIO.h"

using NSCam::NSCamFeature::NSFeaturePipe::NextIO_Policy;
using NSCam::NSCamFeature::NSFeaturePipe::IOCtrl;
using NSCam::NSCamFeature::NSFeaturePipe::IOReqMap;
using NSCam::NSCamFeature::NSFeaturePipe::IOReqInfo;
using NSCam::NSCamFeature::NSFeaturePipe::IOStreamType;
using NSCam::NSCamFeature::NSFeaturePipe::IOStreamOutMap;
using NSCam::NSCamFeature::NSFeaturePipe::TestPipe;
using NSCam::NSCamFeature::NSFeaturePipe::TestNode;
using NSCam::NSCamFeature::NSFeaturePipe::TestPool;

using NSCam::PPUtil::LogString;
using NSCam::PPUtil::SENSOR_ID;

using Policy = NextIO_Policy;

TestPipe P;

IOCtrl test_basic();
IOCtrl test_preview();
IOCtrl test_record();
IOCtrl test_mtk_pre_eis();
IOCtrl test_mtk_post_eis();
IOCtrl test_tpi_eis();
IOCtrl test_sat_1();
IOCtrl test_sat_2();
IOCtrl test_sat_3();
IOCtrl test_tpi_vsdof_mtk_eis();

enum class TestID : unsigned {
  BASIC,
  PREVIEW,
  RECORD,
  MTK_PRE_EIS,
  MTK_POST_EIS,
  TPI_EIS,
  SAT_1,
  SAT_2,
  SAT_3,
  VSDOF,
  INVALID,
};

unsigned toMask(TestID id) {
  return (id == TestID::INVALID) ? 0
                                 : (1 << static_cast<unsigned>(id));
}

struct Test {
  TestID mID;
  const char* mName;
  IOCtrl mCtrl;
} gTestTable[] = {
  { TestID::BASIC,        "basic",        test_basic() },
  { TestID::PREVIEW,      "preview",      test_preview() },
  { TestID::RECORD,       "record",       test_record() },
  { TestID::MTK_PRE_EIS,  "mtk_pre_eis",  test_mtk_pre_eis() },
  { TestID::MTK_POST_EIS, "mtk_post_eis", test_mtk_post_eis() },
  { TestID::TPI_EIS,      "tpi_eis",      test_tpi_eis() },
  { TestID::SAT_1,        "sat_1",        test_sat_1() },
  { TestID::SAT_2,        "sat_2",        test_sat_2() },
  { TestID::SAT_3,        "sat_3",        test_sat_3() },
  { TestID::VSDOF,        "vsdof",        test_tpi_vsdof_mtk_eis() },
};

int parse(int argc, const char* argv[]) {
  int mask = 0;
  for (int i = 1; i < argc; ++i) {
    for (const auto& t : gTestTable) {
      if (strcmp(argv[i], t.mName) == 0) {
        mask |= toMask(t.mID);
        break;
      }
    }
  }
  return (argc > 1) ? mask : ~0;
}

void check(TestID testID, const char* str, IOCtrl ctrl);

int main(int argc, const char* argv[]) {
  cls();

  int mask = parse(argc, argv);

  if (mask) {
    for (const auto& t : gTestTable) {
      if (toMask(t.mID) & mask) {
        check(t.mID, t.mName, t.mCtrl);
      }
    }
    printLineBreak();
  } else {
    MY_LOGD("Usage: %s [test_case]", argv[0]);
    for (const auto& t : gTestTable) {
      MY_LOGD("  case: %s", t.mName);
    }
  }
  return 0;
}

void addOutIO(IOStreamOutMap& outs, const SENSOR_ID& sensor,
              const IOStreamType &stream) {
  IOCtrl::NextIO_T nextIO(sensor);
  nextIO.mStream = stream;
  nextIO.mBuffer = TestPool::makeBuffer();
  outs[stream].push_back(nextIO);
}

void check(TestID id, const char* str, IOCtrl ctrl) {
  IOReqInfo reqInfo;
  IOReqMap reqMap;
  IOStreamOutMap outStream;
  SENSOR_ID master(1);
  SENSOR_ID slave(2);
  reqInfo.mSensorIDs.mMaster = master;
  reqInfo.mSensorIDs.mAll.push_back(master);
  reqInfo.mGroupA = master;

  if ((id == TestID::SAT_1) ||
      (id == TestID::SAT_2) ||
      (id == TestID::SAT_3) ||
      (id == TestID::VSDOF)) {
    reqInfo.mSensorIDs.mAll.push_back(slave);
    reqInfo.mGroupB = slave;

    addOutIO(outStream, master, IOStreamType::PHYSICAL);
    addOutIO(outStream, slave, IOStreamType::PHYSICAL_2);
  }

  {
    addOutIO(outStream, master, IOStreamType::PREVIEW);
    addOutIO(outStream, master, IOStreamType::RECORD);
  }

  printLineBreak();

  MY_LOGD("<<<<<Test(%s)>>>>>", str);
  ctrl.init();
  ctrl.print();

  MY_LOGD("<<<<<Query(%s)>>>>>", str);
  reqMap = ctrl.prepareReqMap(reqInfo, outStream);

  MY_LOGD("<<<<<Result(%s)>>>>>", str);
  reqMap.print();
}

IOCtrl test_basic() {
  IOCtrl ctrl;
  IOCtrl::Path_T previewPath, recordPath;

  previewPath.push_back(&P.p2a);
  previewPath.push_back(&P.tpi);
  previewPath.push_back(&P.warp_p);

  recordPath.push_back(&P.p2a);
  recordPath.push_back(&P.tpi);
  recordPath.push_back(&P.warp_r);

  ctrl.configStreamPath(IOCtrl::Stream_T::PREVIEW, previewPath);
  ctrl.configStreamPath(IOCtrl::Stream_T::RECORD, recordPath);

  return ctrl;
}

IOCtrl test_preview() {
  IOCtrl ctrl;
  ctrl.configStreamPath(IOCtrl::Stream_T::PREVIEW,
                 { &P.p2a_1 });

  return ctrl;
}

IOCtrl test_record() {
  IOCtrl ctrl;
  ctrl.configStreamPath(IOCtrl::Stream_T::PREVIEW,
                 { &P.p2a_1});

  ctrl.configStreamPath(IOCtrl::Stream_T::RECORD,
                 { &P.p2a_1});

  return ctrl;
}

IOCtrl test_mtk_pre_eis() {
  IOCtrl ctrl;
  ctrl.configStreamPath(IOCtrl::Stream_T::PREVIEW,
                 { &P.p2a_1 });
  ctrl.configStreamPath(IOCtrl::Stream_T::RECORD,
                 { &P.p2a_2 });

  return ctrl;
}

IOCtrl test_mtk_post_eis() {
  IOCtrl ctrl;
  ctrl.configStreamPath(IOCtrl::Stream_T::PREVIEW,
                 { &P.p2a, &P.warp_p });
  ctrl.configStreamPath(IOCtrl::Stream_T::RECORD,
                 { &P.p2a, &P.warp_r });

  return ctrl;
}

IOCtrl test_tpi_eis() {
  IOCtrl ctrl;
  ctrl.configStreamPath(IOCtrl::Stream_T::PREVIEW,
                 { &P.p2a, &P.tpi, &P.vmdp_p });
  ctrl.configStreamPath(IOCtrl::Stream_T::RECORD,
                 { &P.p2a, &P.tpi, &P.vmdp_r });

  return ctrl;
}

IOCtrl test_sat_1() {
  IOCtrl ctrl;
  ctrl.configStreamPath(IOCtrl::Stream_T::PREVIEW,
                  { &P.root, &P.sat, &P.p2a, &P.warp_p });
  ctrl.configStreamPath(IOCtrl::Stream_T::RECORD,
                  { &P.root, &P.sat, &P.p2a, &P.warp_r });

  return ctrl;
}

IOCtrl test_sat_2() {
  IOCtrl ctrl;
  ctrl.configStreamPath(IOCtrl::Stream_T::PREVIEW,
                  { &P.root, &P.sat, &P.p2a_p, &P.tpi_p });
  ctrl.configStreamPath(IOCtrl::Stream_T::RECORD,
                  { &P.root, &P.sat, &P.p2a_r, &P.tpi_r });

  return ctrl;
}

IOCtrl test_sat_3() {
  IOCtrl ctrl;
  ctrl.configStreamPath(IOCtrl::Stream_T::PREVIEW,
                  { &P.root, &P.p2a_1, &P.sat, &P.vmdp, &P.warp_p });
  ctrl.configStreamPath(IOCtrl::Stream_T::RECORD,
                  { &P.root, &P.p2a_1, &P.sat, &P.vmdp, &P.warp_r });
  ctrl.configStreamPath(IOCtrl::Stream_T::PREVIEW_2,
                  { &P.root, &P.p2a_2, &P.sat, &P.vmdp, &P.warp_p });
  ctrl.configStreamPath(IOCtrl::Stream_T::RECORD_2,
                  { &P.root, &P.p2a_2, &P.sat, &P.vmdp, &P.warp_r });
  ctrl.configStreamPath(IOCtrl::Stream_T::PHYSICAL,
                  { &P.root, &P.p2a_1, &P.sat });
  ctrl.configStreamPath(IOCtrl::Stream_T::PHYSICAL_2,
                  { &P.root, &P.p2a_2, &P.sat });

  return ctrl;
}

IOCtrl test_tpi_vsdof_mtk_eis() {
  IOCtrl ctrl;
/*
  IOCtrl::Path_T previewPath, recordPath, splitPath;

  IOCtrl::Spliter_T spliter(Policy::func_splitSlave);

  previewPath.push_back(&P.p2a_m);
  previewPath.push_back(&P.tpi);
  previewPath.push_back(&P.vmdp);
  previewPath.push_back(&P.warp_p);

  recordPath.push_back(&P.p2a_m);
  recordPath.push_back(&P.tpi);
  recordPath.push_back(&P.vmdp);
  recordPath.push_back(&P.warp_r);

  splitPath.push_back(&P.p2a_s);

  ctrl.configStreamPath(IOCtrl::Stream_T::PREVIEW, previewPath);
  ctrl.configStreamPath(IOCtrl::Stream_T::RECORD, recordPath);

  ctrl.configSplitPath(&P.p2a_merge, spliter, splitPath);

*/
  return ctrl;
}

