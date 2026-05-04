/********************************************************************************************
 *     Copyright [2020] <MediaTek>
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
 "AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
 IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
 FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
 ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
 USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
 TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
 SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 PRINCIPLES.
 ************************************************************************************************/
#ifndef AAA_LSC_MGR_LSC_TEST_LSCMGRAPITEST_H_
#define AAA_LSC_MGR_LSC_TEST_LSCMGRAPITEST_H_

#include <aaa/lsc_mgr/include/LscMgrApiStruct.h>

// C/C++ Headers
#include <cstdint>
#include <vector>

class LscMgrApiTest {
 public:
  explicit LscMgrApiTest(uint32_t i4SensorIdx)
      : m_sensorIdx(i4SensorIdx),
        m_eSensorMode(SENSOR_SCENARIO_ID_NORMAL_PREVIEW),
        m_bLogEn(false),
        m_apiMode(E_TEST_MODE) {}
  ~LscMgrApiTest() {}

  static LscMgrApiTest* GetInstance(uint32_t i4SensorIdx);
  void testAll();

 private:
  uint32_t m_sensorIdx;
  SENSOR_SCENARIO_ID_ENUM m_eSensorMode;
  bool m_bLogEn;
  LSC_API_MODE m_apiMode;

 private:
  // LscMgrApiTest
  bool testInit();
  bool testConfig();
  bool testSetParam();
  bool testCalculate();
  bool testGetResult();
  bool testUninit();

  // PrepareLscTestData
  void prepareInitInfo(lsc_init_info& initInfo);
  void prepareConfigInfo(lsc_config_info& configInfo);
  void prepareInputInfo(lsc_input_info& inputInfo);
  void prepareCalcInfo(lsc_calc_info& calcInfo);
};

#endif  // AAA_LSC_MGR_LSC_TEST_LSCMGRAPITEST_H_
