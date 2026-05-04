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
#define LOG_TAG "LscMgrApiTest"

#include <aaa/lsc_mgr/lsc_test/LscMgrApiTest.h>
#include <ILscMgrApi.h>
#include <LscUtil.h>
#include <aaa_hal_private.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>

#include <memory>

#define MY_INST NS3Av3::INST_T<LscMgrApiTest>
static std::array<MY_INST, SENSOR_IDX_MAX> gMultiton;

LscMgrApiTest* LscMgrApiTest::GetInstance(uint32_t i4SensorIdx) {
  if (i4SensorIdx >= SENSOR_IDX_MAX) {
    LSC_ERR("Unsupport sensor Index: %d", i4SensorIdx);
    return nullptr;
  }

  MY_INST& rSingleton = gMultiton[i4SensorIdx];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<LscMgrApiTest>(i4SensorIdx);
  });

  return rSingleton.instance.get();
}

void LscMgrApiTest::testAll() {
  LSC_LOG("Testing ");
  uint32_t failCount = 0;

  if (false == testInit()) {
    LSC_ERR("Init test Fail");
    ++failCount;
  } else {
    LSC_LOG("Init test pass");
  }
  if (false == testConfig()) {
    LSC_ERR("Config test Fail");
    ++failCount;
  } else {
    LSC_LOG("Config test pass");
  }
  if (false == testSetParam()) {
    LSC_ERR("SetParam test Fail");
    ++failCount;
  } else {
    LSC_LOG("SetParam test pass");
  }
  if (false == testCalculate()) {
    LSC_ERR("Calculate test Fail");
    ++failCount;
  } else {
    LSC_LOG("Calculate test pass");
  }
  if (false == testGetResult()) {
    LSC_ERR("GetResult test Fail");
    ++failCount;
  } else {
    LSC_LOG("GetResult test pass");
  }
  if (false == testUninit()) {
    LSC_ERR("Uninit test Fail");
    ++failCount;
  } else {
    LSC_LOG("Uninit test pass");
  }

  bool testPass = (0 == failCount);
  if (testPass) {
    LSC_LOG("#### LscMgrApi test completed successfully ####");
  } else {
    LSC_ERR("LscMgrApi test Fail !!! Case fail count: %d", failCount);
  }

  LSC_LOG("Sleep 2ms for preCrop thread");
  usleep(2000);
  LSC_LOG("Sleep 2ms done");

  return;
}

bool LscMgrApiTest::testInit() {
  bool result = true;

  if (!ILscMgrApi::GetInstance(m_sensorIdx)) {
    LSC_ERR("Null instance");
    return false;
  }

  // prepare test input data
  lsc_init_info initInfo = {};
  prepareInitInfo(initInfo);

  LSC_LOG("Call LSC MGR API with m_sensorIdx(%d)", m_sensorIdx);

  bool initResult = ILscMgrApi::GetInstance(m_sensorIdx)->Init(initInfo);
  if (false == initResult) {
    LSC_ERR("Init fail");
    result = false;
  }

  // check crop info
  uint32_t SensorModeNum = initInfo.sensorStaticInfo.SensorModeNum;
  uint32_t w2_tg_size =
    initInfo.sensorStaticInfo.mode_stats[0].cropInfo.w2_tg_size;
  uint32_t h2_tg_size =
    initInfo.sensorStaticInfo.mode_stats[0].cropInfo.h2_tg_size;
  bool isSensorStaticInfoNull =
      (0 == SensorModeNum) || (0 == w2_tg_size) || (0 == h2_tg_size);
  if (isSensorStaticInfoNull) {
    LSC_ERR(
        "m_sensorStaticInfo has null: SensorModeNum(%d), w2_tg_size(%d), "
        "h2_tg_size(%d)",
        SensorModeNum, w2_tg_size, h2_tg_size);
    result = false;
  }
  return result;
}

bool LscMgrApiTest::testConfig() {
  bool result = true;

  if (!ILscMgrApi::GetInstance(m_sensorIdx)) {
    LSC_ERR("Null instance");
    return false;
  }

  lsc_config_info configInfo = {};
  prepareConfigInfo(configInfo);

  bool configResult = ILscMgrApi::GetInstance(m_sensorIdx)->Config(configInfo);
  if (false == configResult) {
    LSC_ERR("Config fail");
    result = false;
  }
  return result;
}

bool LscMgrApiTest::testSetParam() {
  bool result = true;

  if (!ILscMgrApi::GetInstance(m_sensorIdx)) {
    LSC_ERR("Null instance");
    return false;
  }

  lsc_input_info inputInfo = {};
  prepareInputInfo(inputInfo);

  bool setParamResult =
    ILscMgrApi::GetInstance(m_sensorIdx)->SetParam(inputInfo);
  if (false == setParamResult) {
    LSC_ERR("SetParam fail");
    result = false;
  }
  return result;
}

bool LscMgrApiTest::testCalculate() {
  bool result = true;

  if (!ILscMgrApi::GetInstance(m_sensorIdx)) {
    LSC_ERR("Null instance");
    return false;
  }

  lsc_calc_info calcInfo = {};
  prepareCalcInfo(calcInfo);

  bool calculateResult =
    ILscMgrApi::GetInstance(m_sensorIdx)->DoCalculation(calcInfo);
  if (false == calculateResult) {
    LSC_ERR("DoCalculation fail");
    result = false;
  }
  return result;
}

bool LscMgrApiTest::testGetResult() {
  bool result = true;

  if (!ILscMgrApi::GetInstance(m_sensorIdx)) {
    LSC_ERR("Null instance");
    return false;
  }

  auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();
  bool getResultReturn =
    ILscMgrApi::GetInstance(m_sensorIdx)->GetResult(uniq_ptr.get());
  if (false == getResultReturn) {
    LSC_ERR("GetResult fail");
    result = false;
  }

  auto outputInfo = reinterpret_cast<lsc_output_info*>(uniq_ptr.get()->data());

  LSC_LOG("Check target: lsc param, tsf stat config, sl2 info, tsfs dgain, RA");

  // check lsc param
  if (16 != outputInfo->lsc_param.x_blk_num ||
      16 != outputInfo->lsc_param.y_blk_num ||
      2048 != outputInfo->lsc_param.x_size ||
      16 != outputInfo->lsc_param.y_size ||
      2048 != outputInfo->lsc_param.stride ||
      0 == outputInfo->lsc_param.table[0]) {
    LSC_ERR("Check lsc param fail: x_blk_num(%d), y_blk_num(%d), x_size(%d), "
      "y_size(%d), stride(%d), table[0](%d)",
      outputInfo->lsc_param.x_blk_num, outputInfo->lsc_param.y_blk_num,
      outputInfo->lsc_param.x_size, outputInfo->lsc_param.y_size,
      outputInfo->lsc_param.stride, outputInfo->lsc_param.table[0]);
    result = false;
  }

  // check tsf stat config
  if (40 != outputInfo->tsf_stat_config.horizontal_num ||
      30 != outputInfo->tsf_stat_config.vertical_num) {
    LSC_ERR("Check tsf stat config fail: horizontal_num(%d), vertical_num(%d)",
      outputInfo->tsf_stat_config.horizontal_num,
      outputInfo->tsf_stat_config.vertical_num);
    result = false;
  }

  // check sl2 info
  if (0 == outputInfo->lsc_isp_info.sl2_info.i4CenterX ||
      0 == outputInfo->lsc_isp_info.sl2_info.i4CenterY ||
      0 == outputInfo->lsc_isp_info.sl2_info.i4R0 ||
      0 == outputInfo->lsc_isp_info.sl2_info.i4R1 ||
      0 == outputInfo->lsc_isp_info.sl2_info.i4R2 ||
      0 == outputInfo->lsc_isp_info.sl2_info.i4Gain1 ||
      0 == outputInfo->lsc_isp_info.sl2_info.i4Gain2 ||
      0 == outputInfo->lsc_isp_info.sl2_info.i4Gain3 ||
      0 == outputInfo->lsc_isp_info.sl2_info.i4Gain4) {
    LSC_ERR("Check sl2 info fail: center(%d, %d), radius(%d, %d, %d), "
      "gain(%d, %d, %d, %d, %d)",
      outputInfo->lsc_isp_info.sl2_info.i4CenterX,
      outputInfo->lsc_isp_info.sl2_info.i4CenterY,
      outputInfo->lsc_isp_info.sl2_info.i4R0,
      outputInfo->lsc_isp_info.sl2_info.i4R1,
      outputInfo->lsc_isp_info.sl2_info.i4R2,
      outputInfo->lsc_isp_info.sl2_info.i4Gain0,
      outputInfo->lsc_isp_info.sl2_info.i4Gain1,
      outputInfo->lsc_isp_info.sl2_info.i4Gain2,
      outputInfo->lsc_isp_info.sl2_info.i4Gain3,
      outputInfo->lsc_isp_info.sl2_info.i4Gain4);
    result = false;
  }

  // check tsfs dgain
  if (1 != outputInfo->tsfs_r1.TSFS_DGAIN.bits.TSFS_REGEN_Y_EN ||
      0 == outputInfo->tsfs_r1.TSFS_DGAIN.bits.TSFS_GAIN) {
    LSC_ERR("Check tsfs dgain fail: TSFS_REGEN_Y_EN(%d), TSFS_GAIN(%d)",
      outputInfo->tsfs_r1.TSFS_DGAIN.bits.TSFS_REGEN_Y_EN,
      outputInfo->tsfs_r1.TSFS_DGAIN.bits.TSFS_GAIN);
    result = false;
  }

  // check RA
  if (32 < outputInfo->curRsvData.u4HwRto ||
      0 == outputInfo->curRsvData.u4HwRto) {
    LSC_ERR("Check RA fail: u4HwRto(%d)", outputInfo->curRsvData.u4HwRto);
    result = false;
  }

  return result;
}

bool LscMgrApiTest::testUninit() {
  if (!ILscMgrApi::GetInstance(m_sensorIdx)) {
    LSC_ERR("Null instance");
    return false;
  }

  lsc_uninit_info uninitInfo = {};
  bool uninitResult = ILscMgrApi::GetInstance(m_sensorIdx)->Uninit(uninitInfo);
  if (false == uninitResult) {
    LSC_ERR("Uninit fail");
  }
  return uninitResult;
}
