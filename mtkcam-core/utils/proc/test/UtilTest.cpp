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
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#include <atomic>
#include <memory>

#include "gtest/gtest.h"
#include "mtkcam-interfaces/utils/proc/Map.h"


namespace NSCam {

TEST(TestUtil, SimpleMap) {
  SimpleMap<int, int> mapInt;
  mapInt.add(0, 10);
  mapInt.add(1, 20);
  EXPECT_EQ(10, mapInt.lookUp(0));
  EXPECT_EQ(20, mapInt.lookUp(1));
  EXPECT_EQ(0, mapInt.invLookUp(10, -1));
  EXPECT_EQ(-1, mapInt.invLookUp(100, -1));
  EXPECT_TRUE(mapInt.contains(1));
  EXPECT_FALSE(mapInt.contains(2));
  EXPECT_EQ(-1, mapInt.lookUp(2, -1));
  int v = -1;
  EXPECT_TRUE(mapInt.lookUp(1, &v));
  EXPECT_EQ(20, v);
  EXPECT_TRUE(mapInt.remove(1));
  EXPECT_FALSE(mapInt.contains(1));

  SimpleMap<int, std::shared_ptr<int>> mapPtr;
  mapPtr.add(0, std::make_shared<int>(10));
  mapPtr.add(1, std::make_shared<int>(20));
  EXPECT_TRUE(mapPtr.lookUp(1) != nullptr);
  EXPECT_TRUE(mapPtr.lookUp(3) == nullptr);
  std::shared_ptr<int> vPtr;
  mapPtr.lookUp(1, &vPtr);
  EXPECT_TRUE(vPtr != nullptr);
}

TEST(TestUtil, QueueMap) {
  QueueMap<int, int> mapInt;
  mapInt.push(0, 10);
  mapInt.push(1, 20);
  mapInt.push(2, 30);
  EXPECT_EQ(10, mapInt.lookUp(0));
  EXPECT_EQ(20, mapInt.lookUp(1));
  EXPECT_TRUE(mapInt.contains(1));
  EXPECT_FALSE(mapInt.contains(5));
  EXPECT_EQ(-1, mapInt.lookUp(5, -1));
  int v = -1;
  EXPECT_TRUE(mapInt.lookUp(1, &v));
  EXPECT_EQ(20, v);
  EXPECT_EQ(20, mapInt.pop(1, -1));
  EXPECT_EQ(10, mapInt.pop(0, -1));

  QueueMap<int, std::shared_ptr<int>> mapPtr;
  mapPtr.push(0, std::make_shared<int>(10));
  mapPtr.push(1, std::make_shared<int>(20));
  EXPECT_TRUE(mapPtr.lookUp(1) != nullptr);
  EXPECT_TRUE(mapPtr.lookUp(3) == nullptr);
  std::shared_ptr<int> vPtr;
  mapPtr.lookUp(1, &vPtr);
  EXPECT_TRUE(vPtr != nullptr);
}

}  // namespace NSCam


int main(int argc, char *argv[]) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
