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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#ifndef UTILS_PROC_TEST_PURELINUX_GTEST_GTEST_H_
#define UTILS_PROC_TEST_PURELINUX_GTEST_GTEST_H_

#include <atomic>
#include <cassert>
#include <cstdio>
#include <iostream>
#include <string>
#include <sstream>
#include <mutex>
#include <utility>
#include <vector>


#define _TEST_PRINT_PASS

namespace testing {

class RunningIndicator {
 public:
  RunningIndicator() : mState(0) {}

  const char* operator()() {
    int state = mState.fetch_add(1);
    switch (state % 4) {
    case 0: return "^_^";
    case 1: return "$_$";
    case 2: return "X_X";
    case 3: return "*_*";
    default: break;
    }
    return "~_~";
  }

 private:
  std::atomic_int mState;
};

static std::mutex gPrintMutex;
static RunningIndicator gRunInd;


template <typename ... _Arg>
inline void frmPf(_Arg&& ... argv) {
  char buffer[1024];
  ::snprintf(buffer, sizeof(buffer), std::forward<_Arg>(argv)...);
  buffer[sizeof(buffer) - 1] = '\0';

  std::lock_guard<std::mutex> lock(gPrintMutex);
  std::cout << buffer << std::endl;
}

template <typename ... _Arg>
inline void passPf(const char* file, unsigned int lineNum,
    const char* val1, const char* stat, const char* val2) {
#ifdef _TEST_PRINT_PASS
  frmPf("     %s:%u %s %s %s  - pass  %s", file, lineNum, val1, stat, val2,
    gRunInd());
#endif
}

template <typename ... _Arg>
inline void failPf(const char* file, unsigned int lineNum,
    const char* val1, const char* stat, const char* val2) {
  frmPf(" [F] %s:%u %s %s %s  - FAILED", file, lineNum, val1, stat, val2);
}

template <typename _T>
std::string strOf(const _T& v) {
  std::stringstream stream;
  stream << v;
  return stream.str();
}

template <>
std::string strOf<bool>(const bool& v) {
  if (v)
    return std::string("true");
  return std::string("false");
}

template <typename _T>
std::string strOf(std::string eval, const _T& v) {
  std::string vStr = strOf(v);
  if (eval == vStr)
    return std::move(eval);

  std::stringstream stream;
  stream << eval << "(" << vStr << ")";
  return stream.str();
}

#define _STROF(eval, v) testing::strOf(eval, v).c_str()

static constexpr const char *_RUN_ =    "[ RUN      ]";
static constexpr const char *_OK_ =     "[       OK ]";
static constexpr const char *_FAILED_ = "[  FAILED  ]";
static constexpr const char *_PASSED_ = "[  PASSED  ]";

using TestCaseFuncPtr = void (*)();

struct TestCase {
  std::string name;
  TestCaseFuncPtr func;

  TestCase(const char* _name, TestCaseFuncPtr _func) :
    name(_name), func(_func) { }
};

static std::vector<testing::TestCase> gTestCases;
// There may be in-function class & lambda
static std::atomic_int gLocalFailCount;
static const char* gFilter = nullptr;

class AddTestCase {
 public:
  AddTestCase(const char *name, TestCaseFuncPtr ptr) {
    gTestCases.emplace_back(name, ptr);
  }
};

void InitGoogleTest(int* argc, char* argv[]) {
  if (*argc >= 2) {
    gFilter = argv[1];
  }
}

int runTest() {
  int casesRan = 0;
  int totalFailCases = 0;
  int totalFailCount = 0;

  frmPf("[==========] Total %zu test cases.", gTestCases.size());

  for (auto& testCase : gTestCases) {
    if (gFilter != nullptr) {
      if (testCase.name.find(gFilter) == std::string::npos)
        continue;
    }

    frmPf("%s %s", _RUN_, testCase.name.c_str());
    gLocalFailCount.store(0);
    testCase.func();
    int localFailCount =
        gLocalFailCount.load(std::memory_order_seq_cst);
    if (localFailCount == 0) {
      frmPf("%s %s", _OK_, testCase.name.c_str());
    } else {
      frmPf("%s %s", _FAILED_, testCase.name.c_str());
      totalFailCases++;
    }
    totalFailCount += localFailCount;
    casesRan++;
  }

  if (totalFailCases > 0) {
    frmPf("%s %u tests, %d failed", _FAILED_, casesRan, totalFailCases);
  } else {
    frmPf("%s %u tests ran.", _PASSED_, casesRan);
  }

  return 0;
}

}  // namespace testing


#define TEST(test_suite_name, test_name) \
  void test_suite_name##_##test_name(); \
  static testing::AddTestCase add_##test_suite_name##_##test_name(\
      #test_suite_name "." #test_name, &test_suite_name##_##test_name); \
  void test_suite_name##_##test_name()

#define _ADD_FAIL_COUNT() \
    testing::gLocalFailCount.fetch_add(1, std::memory_order_release)

#define EXPECT_EQ(expect, eval) do {\
    auto expectValue = (expect); \
    auto evalValue = (eval); \
    if ((expect) == evalValue) { \
      testing::passPf(__FILE__, __LINE__, \
          _STROF(#expect, expectValue), "==", _STROF(#eval, evalValue)); \
    } else { \
      testing::failPf(__FILE__, __LINE__, \
          _STROF(#expect, expectValue), "==", _STROF(#eval, evalValue)); \
      _ADD_FAIL_COUNT(); \
    } \
  } while (0)

#define EXPECT_GT(_val1, _val2) do {\
    auto val1 = (_val1); \
    auto val2 = (_val2); \
    if (val1 > val2) { \
      testing::passPf(__FILE__, __LINE__, \
          _STROF(#_val1, val1), ">", _STROF(#_val2, val2)); \
    } else { \
      testing::failPf(__FILE__, __LINE__, \
          _STROF(#_val1, val1), ">", _STROF(#_val2, val2)); \
      _ADD_FAIL_COUNT(); \
    } \
  } while (0)

#define EXPECT_GE(_val1, _val2) do {\
    auto val1 = (_val1); \
    auto val2 = (_val2); \
    if (val1 >= val2) { \
      testing::passPf(__FILE__, __LINE__, \
          _STROF(#_val1, val1), ">=", _STROF(#_val2, val2)); \
    } else { \
      testing::failPf(__FILE__, __LINE__, \
          _STROF(#_val1, val1), ">=", _STROF(#_val2, val2)); \
      _ADD_FAIL_COUNT(); \
    } \
  } while (0)

#define EXPECT_LT(_val1, _val2) do {\
    auto val1 = (_val1); \
    auto val2 = (_val2); \
    if (val1 < val2) { \
      testing::passPf(__FILE__, __LINE__, \
          _STROF(#_val1, val1), "<", _STROF(#_val2, val2)); \
    } else { \
      testing::failPf(__FILE__, __LINE__, \
          _STROF(#_val1, val1), "<", _STROF(#_val2, val2)); \
      _ADD_FAIL_COUNT(); \
    } \
  } while (0)

#define EXPECT_LE(_val1, _val2) do {\
    auto val1 = (_val1); \
    auto val2 = (_val2); \
    if (val1 <= val2) { \
      testing::passPf(__FILE__, __LINE__, \
          _STROF(#_val1, val1), "<=", _STROF(#_val2, val2)); \
    } else { \
      testing::failPf(__FILE__, __LINE__, \
          _STROF(#_val1, val1), "<=", _STROF(#_val2, val2)); \
      _ADD_FAIL_COUNT(); \
    } \
  } while (0)

#define EXPECT_TRUE(eval) do { \
    bool evalValue = static_cast<bool>(eval); \
    if (evalValue) { \
      testing::passPf(__FILE__, __LINE__, \
          _STROF(#eval, evalValue), "expect", "true"); \
    } else { \
      testing::failPf(__FILE__, __LINE__, \
          _STROF(#eval, evalValue), "expect", "true"); \
      _ADD_FAIL_COUNT(); \
    } \
  } while (0)

#define EXPECT_FALSE(eval) do { \
    bool evalValue = static_cast<bool>(eval); \
    if (!(evalValue)) { \
      testing::passPf(__FILE__, __LINE__, \
          _STROF(#eval, evalValue), "expect", "false"); \
    } else { \
      testing::failPf(__FILE__, __LINE__, \
          _STROF(#eval, evalValue), "expect", "false"); \
      _ADD_FAIL_COUNT(); \
    } \
  } while (0)

#define ASSERT_TRUE(eval) do { \
    bool evalValue = static_cast<bool>(eval); \
    if (!(evalValue)) { \
      testing::passPf(__FILE__, __LINE__, \
          _STROF(#eval, evalValue), "must be", "true"); \
    } \
    assert(eval); \
  } while (0)

#define RUN_ALL_TESTS() testing::runTest()

#endif  // UTILS_PROC_TEST_PURELINUX_GTEST_GTEST_H_
