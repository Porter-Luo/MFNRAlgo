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
#include <cstring>
#include <memory>
#include <mutex>

#include "gtest/gtest.h"
#include "mtkcam-interfaces/utils/proc/SMeta.h"


namespace NSCam {

// [1] Define enum class
enum TestMetaKey {
  KEY_INT,
  KEY_SUB_META,
  KEY_BUFFER,
  KEY_OBJECT
};

enum AnotherMetaKey {
  KEY_ANO_INT,
  KEY_ANO_OBJECT
};

// [2] Define struct, inherit from SMetaValue
struct TestMetaInt : public SMetaValue {
  std::atomic_int v1;
  std::atomic_int v2;

  explicit TestMetaInt(int _v1, int _v2 = 0)
    : v1(_v1), v2(_v2) {}
};


struct TestMetaBuffer : public SMetaValue {
  char buffer[10];

  TestMetaBuffer() {
    memset(buffer, 0, sizeof(buffer));
  }
};

class TestObject : public SMetaValue {
 public:
  explicit TestObject(int v) : mValue(v) {}

  int get() const {
    std::lock_guard<std::mutex> lock(mMutex);
    return mValue;
  }

  int set(int v) {
    std::lock_guard<std::mutex> lock(mMutex);
    return mValue = v;
  }

 private:
  mutable std::mutex mMutex;
  int mValue;
};

// [3] Declare the key-struct assiciation
// Must put only in NSCam namespace(no sub namespace)
ASSOCIATE_SMETA_TYPE(KEY_INT, TestMetaInt);
ASSOCIATE_SMETA_TYPE(KEY_SUB_META, FreeSMeta<>);
ASSOCIATE_SMETA_TYPE(KEY_BUFFER, TestMetaBuffer);
ASSOCIATE_SMETA_TYPE(KEY_OBJECT, TestObject);
// AnotherMetaKey
ASSOCIATE_SMETA_TYPE(KEY_ANO_INT, TestMetaInt);
ASSOCIATE_SMETA_TYPE(KEY_ANO_OBJECT, TestObject);

template <>
struct SMetaConfig<AnotherMetaKey> {
  static constexpr size_t FAST_MAP_SIZE = 2;
};


TEST(TestSMeta, Basic) {
  SMeta<TestMetaKey> meta;
  meta.put<KEY_OBJECT>(std::make_shared<TestObject>(5));
  EXPECT_EQ(5, meta.get<KEY_OBJECT>()->get());

  bool succWrite = meta.put<KEY_OBJECT>(
      std::make_shared<TestObject>(10), false);
  EXPECT_FALSE(succWrite);  // Refuse write
  EXPECT_EQ(5, meta.get<KEY_OBJECT>()->get());

  succWrite = meta.put<KEY_OBJECT>(std::make_shared<TestObject>(10), true);
  EXPECT_TRUE(succWrite);
  EXPECT_EQ(10, meta.get<KEY_OBJECT>()->get());

  EXPECT_TRUE(meta.consume<KEY_OBJECT>());
  EXPECT_FALSE(meta.get<KEY_OBJECT>());

  meta.put<KEY_OBJECT>(std::make_shared<TestObject>(15));
  EXPECT_TRUE(meta.getNoNull<KEY_OBJECT>());
  EXPECT_TRUE(meta.consumeNoNull<KEY_OBJECT>());
  EXPECT_FALSE(meta.get<KEY_OBJECT>());

  // meta.put<KEY_ANO_INT>(std::make_shared<TestObject>(0));
}


static void test_MultiOper_ConstStrictMeta(
    const SMeta<TestMetaKey> &meta) {
  std::shared_ptr<TestMetaBuffer> buffer;
  meta.multiOper([&](const LockedSMeta<TestMetaKey>& lMeta) {
    auto testInt = lMeta.get<KEY_INT>();
    EXPECT_EQ(20, testInt->v1.load());
    EXPECT_EQ(30, testInt->v2.load());

    auto obj = lMeta.get<KEY_OBJECT>();
    EXPECT_EQ(10, obj->get());

    std::shared_ptr<FreeSMeta<>> subMeta = lMeta.get<KEY_SUB_META>();
    std::shared_ptr<TestObject> objInSub =
        subMeta->castGet<TestObject>(0);
    EXPECT_EQ(80, objInSub->get());

    buffer = lMeta.get<KEY_BUFFER>();
    EXPECT_TRUE(buffer);
  });
}


TEST(TestSMeta, MultiOper) {
  SMeta<TestMetaKey> meta;

  meta.multiOper([](LockedSMeta<TestMetaKey>& lMeta) {
    lMeta.put<KEY_INT>(std::make_shared<TestMetaInt>(20, 30));
    lMeta.put<KEY_OBJECT>(std::make_shared<TestObject>(10));

    auto subMeta = std::make_shared<FreeSMeta<>>();
    subMeta->set(0, std::make_shared<TestObject>(80));
    lMeta.put<KEY_SUB_META>(subMeta);

    lMeta.put<KEY_BUFFER>(std::make_shared<TestMetaBuffer>());
  });

  std::shared_ptr<TestMetaBuffer> buffer;
  meta.multiOper([&](LockedSMeta<TestMetaKey>& lMeta) {
    auto testInt = lMeta.get<KEY_INT>();
    EXPECT_EQ(20, testInt->v1.load());
    EXPECT_EQ(30, testInt->v2.load());

    auto obj = lMeta.get<KEY_OBJECT>();
    EXPECT_EQ(10, obj->get());

    std::shared_ptr<FreeSMeta<>> subMeta = lMeta.get<KEY_SUB_META>();
    std::shared_ptr<TestObject> objInSub =
        subMeta->castGet<TestObject>(0);
    EXPECT_EQ(80, objInSub->get());

    buffer = lMeta.get<KEY_BUFFER>();
    EXPECT_TRUE(buffer);
  });

  test_MultiOper_ConstStrictMeta(meta);
}


TEST(TestSMeta, Transfer) {
  SMeta<TestMetaKey> srcMeta;

  srcMeta.multiOper([](LockedSMeta<TestMetaKey>& lMeta) {
    lMeta.put<KEY_INT>(std::make_shared<TestMetaInt>(20, 30));
    lMeta.put<KEY_OBJECT>(std::make_shared<TestObject>(10));

    auto subMeta = std::make_shared<FreeSMeta<>>();
    subMeta->set(0, std::make_shared<TestObject>(80));
    lMeta.put<KEY_SUB_META>(subMeta);

    lMeta.put<KEY_BUFFER>(std::make_shared<TestMetaBuffer>());
  });

  SMeta<AnotherMetaKey> dstMeta;
  transfer(dstMeta, srcMeta,
      [](LockedSMeta<AnotherMetaKey>& lockedDst,
         LockedSMeta<TestMetaKey>& lockedSrc) {
        lockedDst.put<KEY_ANO_INT>(lockedSrc.consume<KEY_INT>());
        lockedDst.put<KEY_ANO_OBJECT>(lockedSrc.get<KEY_OBJECT>());
      });

  dstMeta.multiOper([](LockedSMeta<AnotherMetaKey>& lMeta) {
    EXPECT_TRUE(lMeta.get<KEY_ANO_INT>());
    auto obj = lMeta.get<KEY_ANO_OBJECT>();
    EXPECT_EQ(10, obj->get());
  });
}


}  // namespace NSCam


int main(int argc, char *argv[]) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
