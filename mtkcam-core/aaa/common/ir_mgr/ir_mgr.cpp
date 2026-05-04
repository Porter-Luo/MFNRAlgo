/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2010. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

/********************************************************************************************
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
#define LOG_TAG "ir_mgr"

#include <ir_mgr.h>

#define IR_CUT_DRV_DEV_NAME            ""
#define IR_LED_DRV_DEV_NAME            ""
#define LIGHT_SENSOR_DRV_DEV_NAME      ""
bool m_i4DgbLogE = false;
bool m_i4DgbLog = false;

#define IR_LOG(fmt, arg...) \
    do { \
        if (m_i4DgbLogE) { \
            IR_LOGE(fmt, ##arg); \
        } else { \
            IR_LOGD(fmt, ##arg); \
        } \
    }while(0)

#define IR_LOG_IF(cond, ...) \
    do { \
        if (m_i4DgbLogE) { \
            IR_LOGE_IF(cond, __VA_ARGS__); \
        } else { \
            IR_LOGD_IF(cond, __VA_ARGS__); \
        } \
    }while(0)
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

template <typename T>
struct INST_T {
  std::once_flag onceFlag;
  std::unique_ptr<T> instance;
};

#define IRMGR_IR_IDX_MAX 8
#define MY_INST_IR INST_T<IrMgr>

static std::array<MY_INST_IR, IRMGR_IR_IDX_MAX> gMultiton;

IrMgr& IrMgr::getInstance(int sensorIdx) {
  MY_INST_IR& rSingleton = gMultiton[sensorIdx];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<IrMgr>(sensorIdx);
  });

  return *(rSingleton.instance);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
IrMgr::IrMgr(int32_t sensor_index)
    : m_i4SensorIdx(sensor_index)
    , m_i4AdbControl(false)
    , m_lux_info(-1)
    , m_ir_supported(false)
    , m_mock_mode(0)
    , m_IR_mode(IR_AUTO)
    , m_IR_status(IR_STATUS_DAY)
    , m_ISP_mode(ISP_COLOR)
    , m_IR_bw_mode(IR_BW_MODE_ON)
    , m_IR_sensitivity(50)
    , m_need_updateIR(false)
    , m_need_doIRalgo(true)
    , m_need_luxInfo(false)
    , m_Fd_IR_CUT(-1)
    , m_Fd_IR_LED(-1)
    , m_Fd_Light_Sensor(-1)
    , m_IrCalcThread_alive(ATOMIC_FLAG_INIT)
    , m_IrCalcThreadEnd(false)
    , internalAlgoSelect(true)
    , m_custLibhandle(NULL)
    , m_pfunCustProcess(NULL) {
    memset(&m_IR_calc_info, 0, sizeof(struct ir_calc_info_t));
    IR_LOG_IF(m_i4DgbLog, "[IrMgr] Constructor\n");
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
IrMgr::~IrMgr() {
    IR_LOG_IF(m_i4DgbLog, "[~IrMgr] Deconstructor\n");
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IrMgr::Init(const struct ir_init_info_t& init_data) {
    int ret = 0;
    m_custLibhandle   = NULL;
    m_pfunCustProcess = NULL;
    m_ir_supported = init_data.ir_supported;
    m_mock_mode = init_data.mock_mode;
    m_i4AdbControl = NSCam::Utils::Properties::property_get_int32(
                                    "vendor.debug.IR_adb.enable", 0);
    m_i4DgbLogE = NSCam::Utils::Properties::property_get_int32(
                                    "vendor.debug.IR_LOGe.enable", 0);
    m_i4DgbLog = NSCam::Utils::Properties::property_get_int32(
                                    "vendor.debug.IR_LOG.enable", 0);

    IR_LOG_IF(m_i4DgbLog, "m_ir_supported = %d, m_mock_mode = %d",
            m_ir_supported, m_mock_mode);


    // For Customer so
    m_custLibhandle = dlopen("libcustomerIRmgr.so", RTLD_NOW);
    if (m_custLibhandle == NULL) {
        IR_LOG_IF(m_i4DgbLog, "[%s()] dlopen libcustomerIRmgr.so not found, "
               "internalAlgoSelect = true", __FUNCTION__);
        internalAlgoSelect = true;
    } else {
        m_pfunCustProcess =
            (CustProcess_FUNC)dlsym(m_custLibhandle, "IR_CustProcess");
        if (m_pfunCustProcess == NULL) {
            IR_LOGE("[%s()] dlsym IR_CustProcess fail %s",
                    __FUNCTION__, dlerror());
            internalAlgoSelect = true;
        } else {
            IR_LOG_IF(m_i4DgbLog, "dlsym IR_CustProcess success!!\n");
            internalAlgoSelect = false;
        }
    }
    // For Customer so

    if (internalAlgoSelect) {
        // createIrCalcThread();
        // if (support light sensor)
        //     m_need_luxInfo = true;
        // else
        //     m_need_luxInfo = false;
    } else {
        ret = m_pfunCustProcess(IR_INIT, NULL);
        if (ret) {
            IR_LOGE("IR_CustProcess init fail: %d\n", ret);
            return -1;
        } else {
            IR_LOG_IF(m_i4DgbLog, "IR_CustProcess init success\n");
        }
    }

    return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IrMgr::Config(const struct ir_config_info_t& config_data) {
    m_IR_mode = config_data.ir_mode;
    m_IR_bw_mode = IR_BW_MODE_ON;  // config_data.ir_bw_mode;
    m_IR_sensitivity = config_data.ir_sensitivity;

    return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IrMgr::Start(const struct ir_start_info_t& start_data) {
    IR_LOG_IF(m_i4DgbLog, "[%s() +] \n", __FUNCTION__);
    return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IrMgr::SetParam(const struct ir_input_info_t& input_data) {
    m_IR_mode = input_data.ir_mode;
    m_IR_bw_mode = IR_BW_MODE_ON;  // input_data.ir_bw_mode;
    m_IR_sensitivity = input_data.ir_sensitivity;
    IR_LOG_IF(m_i4DgbLog,
              "m_IR_mode = %d, m_IR_bw_mode = %d, m_IR_sensitivity = %d\n",
              m_IR_mode, m_IR_bw_mode, m_IR_sensitivity);
    return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IrMgr::DoCalculation(const struct ir_calc_info_t& calc_data) {
    int ret = 0;
    m_IR_calc_info = calc_data;

    if (m_i4AdbControl) {
        m_need_updateIR = NSCam::Utils::Properties::property_get_int32(
            "vendor.debug.updateIR.enable", 0);
        m_need_doIRalgo = NSCam::Utils::Properties::property_get_int32(
            "vendor.debug.doIRalgo.enable", 0);
        m_need_luxInfo = NSCam::Utils::Properties::property_get_int32(
            "vendor.debug.luxInfo.enable", 0);
        m_lux_info = NSCam::Utils::Properties::property_get_int32(
            "vendor.debug.luxInfo.value", 0);
        m_IR_mode = (IR_MODE_T)NSCam::Utils::Properties::property_get_int32(
            "vendor.debug.ir_mgr.m_IR_mode", 0);
        m_IR_bw_mode =
            (IR_BW_MODE_T)NSCam::Utils::Properties::property_get_int32(
            "vendor.debug.ir_mgr.m_IR_bw_mode", 1);
        m_IR_sensitivity = NSCam::Utils::Properties::property_get_int32(
            "vendor.debug.ir_mgr.m_IR_sensitivity", 0);
    }

    if (internalAlgoSelect) {
        doIRalgo();
    } else {
        ret = m_pfunCustProcess(IR_DO_CALC_IR, &m_IR_calc_info);
        if (ret) {
            IR_LOGE("IR_DO_CALC_IR fail: %d\n", ret);
            return -1;
        } else {
            IR_LOG_IF(m_i4DgbLog, "IR_DO_CALC_IR success\n");
        }
    }
    return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IrMgr::GetInfo(std::vector<uint8_t>* const ir_output) {
    ir_output->resize(sizeof(ir_output_info));
    auto p = reinterpret_cast<ir_output_info*>(ir_output->data());
    getIRstatus(m_IR_status);
    getISPmode(m_ISP_mode);

    if (m_ir_supported) {
        p->ir_status = m_IR_status;
        p->ir_isp_info.isp_mode = m_ISP_mode;
    } else {
        p->ir_status = IR_STATUS_DAY;
        p->ir_isp_info.isp_mode = ISP_COLOR;
    }

    // mock mode default setting
    if (m_mock_mode) {
        p->ir_status = IR_STATUS_DAY;
        p->ir_isp_info.isp_mode = ISP_COLOR;
    }

    IR_LOG_IF(m_i4DgbLog, "ir_status = %d, isp_mode = %d, IR_BW_mode = %d\n",
            p->ir_status, p->ir_isp_info.isp_mode, m_IR_bw_mode);

    return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IrMgr::Stop() {
  return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IrMgr::Uninit() {
    IR_LOG_IF(m_i4DgbLog, "[%s() +] \n", __FUNCTION__);
    int ret = 0;

    if (internalAlgoSelect) {
        // destroyIrCalcThread();
    } else {
        ret = m_pfunCustProcess(IR_UNINIT, NULL);
        if (ret) {
            IR_LOGE("[%s()] IR_UNINIT fail: %d\n", __FUNCTION__, ret);
        } else {
            IR_LOG_IF(m_i4DgbLog, "[%s()] IR_UNINIT success\n", __FUNCTION__);
        }

        m_pfunCustProcess = NULL;

        ret = dlclose(m_custLibhandle);
        if (ret) {
            IR_LOGE("[%s()] dlclose fail: %d\n", __FUNCTION__, ret);
            return -1;
        } else {
            IR_LOG_IF(m_i4DgbLog, "[%s()] dlclose success\n", __FUNCTION__);
        }
    }
    return 0;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IrMgr::doIRalgo() {
    static int ir_night_counter = 0;
    static int ir_day_counter = 0;
    if (m_IR_mode == IR_AUTO) {
        if (m_IR_calc_info.ir_algo_input_info.uiCurrGain[0] > 3600 ||
            m_IR_calc_info.ir_algo_input_info.uiCurrGain[1] > 3600 ||
            m_IR_calc_info.ir_algo_input_info.uiCurrGain[2] > 3600 ||
            m_IR_calc_info.ir_algo_input_info.uiCurrGain[3] > 3600) {
            ir_day_counter = 0;
            ir_night_counter++;
            if (ir_night_counter > 20) {
                m_IR_status = IR_STATUS_NIGHT;
                IR_LOG_IF(m_i4DgbLog,
                "m_IR_mode = IR_AUTO, m_IR_status = IR_STATUS_NIGHT");
                ir_night_counter = 0;
            }
        } else {
            ir_night_counter = 0;
            ir_day_counter++;
            if (ir_day_counter > 20) {
                m_IR_status = IR_STATUS_DAY;
                IR_LOG_IF(m_i4DgbLog,
                "m_IR_mode = IR_AUTO, m_IR_status = IR_STATUS_DAY");
                ir_day_counter = 0;
            }
        }
    } else if (m_IR_mode == IR_DAY) {
        m_IR_status = IR_STATUS_DAY;
        IR_LOG_IF(m_i4DgbLog,
                  "m_IR_mode = IR_DAY, m_IR_status = IR_STATUS_DAY");
    } else if (m_IR_mode == IR_NIGHT) {
        m_IR_status = IR_STATUS_NIGHT;
        IR_LOG_IF(m_i4DgbLog,
                  "m_IR_mode = IR_NIGHT, m_IR_status = IR_STATUS_NIGHT");
    }

    return 0;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IrMgr::updateIR() {
    return 0;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IrMgr::getISPmode(ISP_MODE_T &result) {
    getIRstatus(m_IR_status);
    getIRBWMode(m_IR_bw_mode);

    if (m_IR_status == IR_STATUS_NIGHT) {
        if (m_IR_bw_mode) {
            result = ISP_MONO;
        } else {
            result = ISP_COLOR;
        }
    } else {
        result = ISP_COLOR;
    }
    m_ISP_mode = result;

    return 0;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IrMgr::getIRstatus(IR_STATUS_T &result) {
    if (internalAlgoSelect) {
        result = m_IR_status;
    } else {
        m_pfunCustProcess(IR_GET_IR_STATUS, &result);
        m_IR_status = result;
    }

    return 0;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IrMgr::getIRBWMode(IR_BW_MODE_T &result) {
    if (internalAlgoSelect) {
        result = m_IR_bw_mode;
    } else {
        m_pfunCustProcess(IR_GET_IR_BW_MODE, &result);
        m_IR_bw_mode = result;
    }

    return 0;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IrMgr::setIRBWMode(IR_BW_MODE_T input) {
    if (internalAlgoSelect) {
        m_IR_bw_mode = input;
    } else {
        m_pfunCustProcess(IR_SET_IR_BW_MODE, &input);
        m_IR_bw_mode = input;
    }
    IR_LOG_IF(m_i4DgbLog, "IR BW mode = %d\n", m_IR_bw_mode);

    return 0;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IrMgr::getLuxInfo() {
    int32_t ret = 0;
    // Peripheral control
    // ret = ioctl(m_Fd_Light_Sensor, ICR_NIGHT, &m_lux_info);
    if (ret < 0) {
        IR_LOGE("[%s()] Get light sensor info fail:(%d)", __FUNCTION__, ret);
    } else {
        IR_LOG_IF(m_i4DgbLog, "[%s()] Lux info = %d", __FUNCTION__, m_lux_info);
    }
    return 0;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IrMgr::getIRmode(IR_MODE_T &result) {
    if (internalAlgoSelect) {
        result = m_IR_mode;
    } else {
        m_pfunCustProcess(IR_GET_IR_MODE, &result);
        m_IR_mode = result;
    }
    IR_LOG_IF(m_i4DgbLog, "ir mode = %d\n", m_IR_mode);

    return 0;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IrMgr::setIRmode(IR_MODE_T input) {
    if (internalAlgoSelect) {
        m_IR_mode = input;
    } else {
        m_pfunCustProcess(IR_SET_IR_MODE, &input);
        m_IR_mode = input;
    }
    IR_LOG_IF(m_i4DgbLog, "ir mode = %d\n", m_IR_mode);

    return 0;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IrMgr::getSensitivity(MINT32 &result) {
    if (internalAlgoSelect) {
        result = m_IR_sensitivity;
    } else {
        m_pfunCustProcess(IR_GET_SENSITIVITY, &result);
        m_IR_sensitivity = result;
    }
    IR_LOG_IF(m_i4DgbLog, "ir sensitivity = %d\n", m_IR_sensitivity);

    return 0;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IrMgr::setSensitivity(MINT32 input) {
    if (input < 0 || input > 100) {
        IR_LOGE("[%s()] Wrong sensitivity input = %d, use default vaule 50\n",
                __FUNCTION__, input);
        input = 50;
    }

    if (internalAlgoSelect) {
        m_IR_sensitivity = input;
    } else {
        m_pfunCustProcess(IR_SET_SENSITIVITY, &input);
        m_IR_sensitivity = input;
    }
    IR_LOG_IF(m_i4DgbLog, "[%s()] ir sensitivity = %d\n", __FUNCTION__, input);

    return 0;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void IrMgr::createIrCalcThread() {
    if (!m_IrCalcThread_alive.test_and_set()) {
        IR_LOG_IF(m_i4DgbLog, "[%s] +", __FUNCTION__);
        m_IrCalcThread = std::thread(onIrCalcThreadLoop, this);
        IR_LOG_IF(m_i4DgbLog, "[%s] -", __FUNCTION__);
    }
}
/******************************************************************************
*
*******************************************************************************/
void IrMgr::destroyIrCalcThread() {
    std::lock_guard<std::mutex> lock(mLock);

    m_IrCalcThreadEnd = MTRUE;

    if (m_IrCalcThread_alive.test_and_set()) {
        // There is no more User after decrease one User
        m_IrCalcThread.join();
        m_IrCalcThread_alive.clear();
        IR_LOG_IF(m_i4DgbLog, "[%s] -", __FUNCTION__);
    }
}
/******************************************************************************
*
*******************************************************************************/
void IrMgr::changeIrCalcThreadSetting() {
    // (1) set name
    ::prctl(PR_SET_NAME, "IRCalcThread", 0, 0, 0);

    // (2) set policy/priority
    int const expect_policy     = SCHED_OTHER;
    int const expect_priority   = NICE_CAMERA_AE;
    int policy = 0, priority = 0;
    NSCam::Utils::setThreadPriority(expect_policy, expect_priority);
    NSCam::Utils::getThreadPriority(policy, priority);

    IR_LOG_IF(m_i4DgbLog,
        "[IrMgr::onIrCalcThreadLoop] policy:(expect, result)=(%d, %d), "
        "priority:(expect, result)=(%d, %d)"
        , expect_policy, policy, expect_priority, priority);
}
/******************************************************************************
*
*******************************************************************************/
void* IrMgr::onIrCalcThreadLoop(MVOID *arg) {
    IR_LOG("[%s] +", __FUNCTION__);

    IrMgr *_this = reinterpret_cast<IrMgr*>(arg);

    // (1) change thread setting
    _this->changeIrCalcThreadSetting();

    // (2) thread-in-loop
    while (1) {
        if (_this->m_IrCalcThreadEnd) {
            break;
        }

        if (_this->m_need_doIRalgo) {
            if (_this->m_need_luxInfo) {
                _this->getLuxInfo();
            } else {
                _this->doIRalgo();
            }
        } else {
            IR_LOG_IF(m_i4DgbLog, "No need to do IR algo calculation");
        }
    }

    return NULL;
}

