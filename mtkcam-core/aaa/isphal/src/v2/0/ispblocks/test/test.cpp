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


// private headers
#define LOG_TAG "test"
#include <isphalimp/utils/Log.h>
#include <regs/cam_reg.h>
#include <regs/dip_reg.h>
#include <HwBlock.h>

// stl
#include <array>    // std::array
#include <cstddef>  // offsetof
#include <cstdint>  // uint64_t
#include <cstdio>
#include <cstdlib>  // std::rand
#include <cstring>  // ::memcmp
#include <ctime>    // std::time
#include <initializer_list>
#include <iostream>
#include <memory>
#include <string>  // std::string
#include <utility>

#define LOGD MTKISPHAL_LOGD
#define LOGE MTKISPHAL_LOGE
inline void newline() {
  LOGD("");
}

// using namespace std;
// using namespace mtk::isphal;
// using namespace mtk::isphal::v1;

/* test cases */
int test_HwBlock();

/* main program */
int main(int argc, char** argv) {
  std::srand(std::time(nullptr));  // update random seed

  int result = 0;
  LOGD("[  Test HwBlock  ]");
  result |= test_HwBlock();
  newline();

  // ------------------------------------------------------------------------
  // Result
  // ------------------------------------------------------------------------
  if (result == 0)
    cout << "[PASS]" << endl;
  else
    cout << "[FAILED]" << endl;

  cout << endl;

  return 0;
}

inline uint32_t genRandomValue() {
  return static_cast<uint32_t>(std::rand());
}

int test_HwBlock() {
  int result = 0;

  typedef struct _dip_a_reg_dgn_ {
    DGN_REG_D1A_DGN_GN0 DGN_D1A_DGN_GN0;
    DGN_REG_D1A_DGN_GN1 DGN_D1A_DGN_GN1;
    DGN_REG_D1A_DGN_GN2 DGN_D1A_DGN_GN2;
    DGN_REG_D1A_DGN_GN3 DGN_D1A_DGN_GN3;
    DGN_REG_D1A_DGN_LINK DGN_D1A_DGN_LINK;
  } dip_a_reg_dgn_t;

  constexpr size_t INDEX =
      TuningBuffer::toIndex(offsetof(dip_a_reg_t, DGN_D1A_DGN_GN0));

  constexpr size_t COUNT = TuningBuffer::toCount(sizeof(dip_a_reg_dgn_t));

  const uint32_t random_value[COUNT] = {
      genRandomValue(), genRandomValue(), genRandomValue(),
      genRandomValue(), genRandomValue(),
  };

  dip_a_reg_dgn_t test_value = {};
  ::memcpy(&test_value, random_value, sizeof(uint32_t) * COUNT);

  {  // test default value is 0
    HwBlock<dip_a_reg_dgn_t, INDEX, COUNT> blk;
    bool b_is_0 = true;
    for (size_t i = 0; i < COUNT; ++i) {
      b_is_0 = b_is_0 && (blk.get(INDEX + i) == 0);
    }
    if (b_is_0) {
      LOGD("Test HwBlock default value 0 --> [OK]");
    } else {
      LOGE("Test HwBlock default value 0 --> [FAILED]");
      result |= -1;
    }
  }
  {  // test given values
    HwBlock<dip_a_reg_dgn_t, INDEX, COUNT> blk(test_value);
    bool test_ok = true;
    for (size_t i = 0; i < COUNT; ++i) {
      test_ok &= (blk.get(INDEX + i) == random_value[i]);
    }
    if (test_ok) {
      LOGD("Test HwBlock with the given value --> [OK]");
    } else {
      LOGE("Test HwBlock with the given value --> [FAILED]");
      result |= -1;
    }
  }
  {  // test copy, move operators
    HwBlock<dip_a_reg_dgn_t, INDEX, COUNT> blk1, blk2(test_value);
    blk1 = blk2;  // copy
    bool test_ok = true;
    for (size_t i = 0; i < COUNT; i++) {
      test_ok &= blk1.get(INDEX + i) == random_value[i];
      test_ok &= blk2.get(INDEX + i) == random_value[i];
    }
    if (test_ok) {
      LOGD("Test copy operator --> [OK]");
    } else {
      LOGE("Test copy operator --> [FAILED]");
      result |= -1;
    }

    blk1 = std::move(blk2);
    test_ok = true;
    for (size_t i = 0; i < COUNT; ++i) {
      test_ok &= blk1.get(INDEX + i) == random_value[i];
      test_ok &= blk2.get(INDEX + i) == 0;
    }
    if (test_ok) {
      LOGD("Test move operator --> [OK]");
    } else {
      LOGE("Test move operator --> [FAILED]");
      result |= -1;
    }
  }
  {  // test refine function objects
    using IspBlockControl = mtk::isphal::v1_0::IspBlockControl;

    IspBlock::RefineFunctionV1_0 refine1 =
        [=](TuningBuffer* tbuf, const IspBlockControl* ctrl) -> int {
      tbuf->set(INDEX, 1024);
      tbuf->set(INDEX + 1, 2048);
      return 0;
    };
    IspBlock::RefineFunctionV1_0 refine2 =
        [=](TuningBuffer* tbuf, const IspBlockControl* ctrl) -> int {
      tbuf->set(INDEX + 1, 10011);
      return 0;
    };

    TuningBuffer tbuf(TuningBuffer::toCount(sizeof(dip_a_reg_t)));
    IspBlockControl ctrl = {};

    HwBlock<dip_a_reg_dgn_t, INDEX, COUNT> blk(test_value);
    blk.addRefine(std::move(refine1));
    blk.apply(&tbuf, &ctrl);
    if (tbuf.get(INDEX) == 1024) {
      LOGD("Test refine objects --> [OK]");
    } else {
      LOGD("Test refine objects --> [FAILED]");
      result |= -1;
    }

    tbuf.clear();
    blk.addRefine(std::move(refine2));
    blk.apply(&tbuf, &ctrl);
    if (tbuf.get(INDEX + 1) == 10011) {
      LOGD("Test sequential refine --> [OK]");
    } else {
      LOGE("Test sequential refine --> [FAILED]");
      result |= -1;
    }
  }
  {  // test decision & get
    constexpr size_t count = TuningBuffer::toCount(sizeof(dip_a_reg_t));
    TuningBuffer tbuf_src(count);
    TuningBuffer tbuf_empty(count);
    uint32_t* p32 = tbuf_src.getData();
    for (size_t i = 0; i < count; ++i)
      *(p32 + i) = genRandomValue();

    HwBlock<dip_a_reg_dgn_t, INDEX, COUNT> blk;
    blk.decision(&tbuf_src);
    blk.get(&tbuf_empty);

    bool test_ok = true;
    for (size_t i = 0; i < COUNT; ++i) {
      test_ok &= blk.get(i + INDEX) == tbuf_src.get(i + INDEX);
    }
    if (test_ok) {
      LOGD("Test HwBlock<>::decision --> [OK]");
    } else {
      LOGE("Test HwBlock<>::decision --> [FAILED]");
      result |= -1;
    }
  }
  return result;
}
