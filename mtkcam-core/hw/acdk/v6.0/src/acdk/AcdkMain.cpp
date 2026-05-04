/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly prohibited.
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
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek Software")
 * have been modified by MediaTek Inc. All revisions are subject to any receiver's
 * applicable license agreements with MediaTek Inc.
 */

///////////////////////////////////////////////////////////////////////////////
// No Warranty
// Except as may be otherwise agreed to in writing, no warranties of any
// kind, whether express or implied, are given by MTK with respect to any MTK
// Deliverables or any use thereof, and MTK Deliverables are provided on an
// "AS IS" basis.  MTK hereby expressly disclaims all such warranties,
// including any implied warranties of merchantability, non-infringement and
// fitness for a particular purpose and any warranties arising out of course
// of performance, course of dealing or usage of trade.  Parties further
// acknowledge that Company may, either presently and/or in the future,
// instruct MTK to assist it in the development and the implementation, in
// accordance with Company's designs, of certain softwares relating to
// Company's product(s) (the "Services").  Except as may be otherwise agreed
// to in writing, no warranties of any kind, whether express or implied, are
// given by MTK with respect to the Services provided, and the Services are
// provided on an "AS IS" basis.  Company further acknowledges that the
// Services may contain errors, that testing is important and Company is
// solely responsible for fully testing the Services and/or derivatives
// thereof before they are used, sublicensed or distributed.  Should there be
// any third party action brought against MTK, arising out of or relating to
// the Services, Company agree to fully indemnify and hold MTK harmless.
// If the parties mutually agree to enter into or continue a business
// relationship or other arrangement, the terms and conditions set forth
// hereunder shall remain effective and, unless explicitly stated otherwise,
// shall prevail in the event of a conflict in the terms in any agreements
// entered into between the parties.
////////////////////////////////////////////////////////////////////////////////
// Copyright (c) 2008, MediaTek Inc.
// All rights reserved.
//
// Unauthorized use, practice, perform, copy, distribution, reproduction,
// or disclosure of this information in whole or in part is prohibited.
////////////////////////////////////////////////////////////////////////////////

//! \file  AcdkMain.cpp

#define LOG_TAG "AcdkMain"

#include "AcdkMain.h"

#include <stdio.h>
#include <stdlib.h>
#include <math.h>

extern "C" {
// #include <stdio.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <linux/fb.h>
#include <linux/kd.h>
#include <semaphore.h>
#include <linux/mtkfb.h>
}

#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>

#include <memory>
#include <vector>

#include "AcdkErrCode.h"

// #ifndef ACDK_DUMMY_ENG
// #include <enc/jpeg_hal.h>
// #endif

/******************************************************************************
* Define Value
*******************************************************************************/
#define LOG_TAG "AcdkMain"

#define MEDIA_PATH "/data/vendor/"

#define SWAP(a, b) {MUINT32 c = (a); (a) = (b); (b) = c; }

#define CAM_FULLSIZE_PREVIEW
// #define CAM_VIDEO_MODE_TEST
#define UNUSED(x) (void)(x)
#define _MAP_BDPTH_TO_IMGFMT(_depth) ({\
    MUINT32 _tmp_fmt;\
    switch (_depth) {\
    case NSCam::RAW_SENSOR_8BIT: _tmp_fmt  = NSCam::eImgFmt_BAYER8;\
        break;\
    case NSCam::RAW_SENSOR_10BIT: _tmp_fmt = NSCam::eImgFmt_BAYER10;\
        break;\
    case NSCam::RAW_SENSOR_12BIT: _tmp_fmt = NSCam::eImgFmt_BAYER12;\
        break;\
    case NSCam::RAW_SENSOR_14BIT: _tmp_fmt = NSCam::eImgFmt_BAYER14;\
        break;\
    default: _tmp_fmt = NSCam::eImgFmt_UNKNOWN;\
        ACDK_LOGE("unknown raw image bit depth(%u)", _depth);\
        break;\
    }\
    _tmp_fmt;\
})

#define PIXEL_BYTE_FP 2

static MINT32 g_acdkMainDebug = 0;
static MINT32 g_dumpRAW = 0;
MINT32 NSACDK::AcdkMain::mSensorDev = 0;

/******************************************************************************
* Global Variable
*******************************************************************************/
// static AcdkMain *g_pAcdkMainObj = NULL;
/*******************************************************************************
*
********************************************************************************/
void NSACDK::AcdkMain::destroyInstance() {
}

/*******************************************************************************
*Constructor
********************************************************************************/
NSACDK::AcdkMain::AcdkMain(ACDK_BYPASS_FLAG bypassFlag)
    :AcdkBase()
    , m_eAcdkMainState(ACDK_MAIN_NONE)
    , mOperaMode(ACDK_OPT_NONE_MODE)
    , mFocusDone(0)
    , mFrameCnt(0)
    , mIsISPEng(MFALSE)
    , mTestPatternOut(0)
    , mCapWidth(0)
    , mCapHeight(0)
    , mCapType(0)
    , mQVWidth(0)
    , mQVHeight(0)
    , mIsSOI(MFALSE)
    , mMFLL_EN(MFALSE)
    , mHDR_EN(0)
    , mEMultiNR(EMultiNR_Off)
    , m_pSensorHalObj(NULL)
    , mSensorCallerName("ACDK")
    , mSensorInit(MFALSE)
    , mSupportedSensorDev(0)
    , mSensorType(0)
    , mSensorOrientation(0)
    , mSensorVFlip(0)
    , mSensorHFlip(0)
    , mSensorIndex(0)
    , mGetCheckSumValue(0)
    , mGetAFInfo(0)
    , mSensorModeNum(0)
    , PureRaw_BufAddr(NULL)
    , Capture_BufAddr(NULL)
    , Capture_Size(0)
    , mStride(0) {
    ACDK_LOGD("+");
    UNUSED(mFocusDone);

    // ====== AcdkMhal ======

    m_pAcdkMhalObj = NULL;
    m_pAcdkMhalObj = NSAcdkMhal::AcdkMhalBase::createInstance(0);
    if (m_pAcdkMhalObj == NULL) {
        ACDK_LOGE("Can not create AcdkMhal obj");
    }

    mCapIMemInfo.size = 0;
    mCapIMemInfo.virtAddr = mCapIMemInfo.phyAddr = NULL;
    mCapIMemInfo.memID = -5;

    memset(&mSensorFormatInfo, 0, sizeof(acdkSensorRawImageInfo_t));
    memset(&mSensorResolution, 0, sizeof(ACDK_SENSOR_RESOLUTION_INFO_STRUCT));
    memset(&sensorStaticInfo, 0, sizeof(NSCam::SensorStaticInfo));

    sal_mem = NULL;

    ACDK_LOGD("-");
}

/*******************************************************************************
*Destructor
********************************************************************************/
NSACDK::AcdkMain::~AcdkMain() {
    ACDK_LOGD("+");

    // g_pAcdkMainObj = NULL;

    if (m_pAcdkMhalObj != NULL) {
        m_pAcdkMhalObj->destroyInstance();
        delete m_pAcdkMhalObj;
        m_pAcdkMhalObj = NULL;
    }

    if (m_pSensorHalObj != NULL) {
        m_pSensorHalObj->destroyInstance();
        m_pSensorHalObj = NULL;
    }

    g_acdkMainDebug = 0;
    g_dumpRAW = 0;

    ACDK_LOGD("-");
}

/*******************************************************************************
* acdkMainGetState
* brif : set state of AcdkMain
*******************************************************************************/
MVOID NSACDK::AcdkMain::acdkMainSetState(NSACDK::acdkMainState_e newState) {
    std::lock_guard<std::mutex> _l(mLock);

    ACDK_LOGD("Now(0x%04x), Next(0x%04x)", m_eAcdkMainState, newState);

    if (newState == ACDK_MAIN_ERROR) {
        goto ACDKMAIN_SET_STATE_EXIT;
    }

    switch (m_eAcdkMainState) {
    case ACDK_MAIN_NONE:
        switch (newState) {
        case ACDK_MAIN_INIT:
        case ACDK_MAIN_UNINIT:
            break;
        default:
            ACDK_LOGE("State error ACDK_MAIN_NONE");
            break;
        }
        break;
    case ACDK_MAIN_INIT:
        switch (newState) {
        case ACDK_MAIN_IDLE:
            break;
        default:
            ACDK_LOGE("State error ACDK_MAIN_INIT");
            break;
        }
        break;
    case ACDK_MAIN_IDLE:
        switch (newState) {
        case ACDK_MAIN_IDLE:
        case ACDK_MAIN_PREVIEW:
        case ACDK_MAIN_CAPTURE:
        case ACDK_MAIN_UNINIT:
            break;
        default:
            ACDK_LOGE("State error ACDK_MAIN_IDLE");
            break;
        }
        break;
    case ACDK_MAIN_PREVIEW:
        switch (newState) {
        case ACDK_MAIN_IDLE:
        case ACDK_MAIN_PREVIEW:
            break;
        default:
            ACDK_LOGE("State error ACDK_MAIN_PREVIEW");
            break;
        }
        break;
    case ACDK_MAIN_CAPTURE:
        switch (newState) {
        case ACDK_MAIN_IDLE:
            break;
        default:
            ACDK_LOGE("State error ACDK_MAIN_CAPTURE");
            break;
        }
        break;
    case ACDK_MAIN_ERROR:
        switch (newState) {
        case ACDK_MAIN_IDLE:
        case ACDK_MAIN_UNINIT:
            break;
        default:
            ACDK_LOGE("State error ACDK_MAIN_ERROR");
            break;
        }
        break;
    default:
        ACDK_LOGE("Unknown state");
        break;
    }

ACDKMAIN_SET_STATE_EXIT:

    m_eAcdkMainState = newState;

    ACDK_LOGD("X, state(0x%04x)", m_eAcdkMainState);
}

/*******************************************************************************
* acdkMainGetState
* brif : get state of AcdkMain
*******************************************************************************/
NSACDK::acdkMainState_e NSACDK::AcdkMain::acdkMainGetState() {
    std::lock_guard<std::mutex> _l(mLock);
    return m_eAcdkMainState;
}

/*******************************************************************************
*
********************************************************************************/
MINT32 NSACDK::AcdkMain::stateMgr(acdkMainState_e nextState) {
    MINT32 err = ACDK_RETURN_NO_ERROR;
    acdkMainState_e curtState = acdkMainGetState();

    ACDK_LOGD("curtState(0x%x),nextState(0x%x)", curtState, nextState);

    if (curtState != ACDK_MAIN_IDLE) {
        if (curtState == ACDK_MAIN_PREVIEW) {  // in preview state
            if (nextState == ACDK_MAIN_PREVIEW) {
                ACDK_LOGD("Already preview");
                err = ACDK_RETURN_ERROR_STATE;
            } else if (nextState == ACDK_MAIN_CAPTURE) {
                ACDK_LOGD("OK for Capture");
            } else {
                ACDK_LOGE("ACDK_MAIN_PREVIEW wrong state(0x%x)", nextState);
                err = ACDK_RETURN_INVALID_PARA;
            }
        } else if (curtState == ACDK_MAIN_CAPTURE) {  // in capture state
            if (nextState == ACDK_MAIN_PREVIEW) {
                ACDK_LOGD("Capturing");
                while (ACDK_MAIN_CAPTURE == acdkMainGetState()) {
                    usleep(200);
                }
                ACDK_LOGD("Capture done");
            } else if (nextState == ACDK_MAIN_CAPTURE) {
                ACDK_LOGD("Already capture");
                err = ACDK_RETURN_ERROR_STATE;
            } else {
                ACDK_LOGE("ACDK_MAIN_CAPTURE wrong state(0x%x)", nextState);
                err = ACDK_RETURN_INVALID_PARA;
            }
        } else {
            ACDK_LOGE("wrong state(0x%x)", nextState);
            err = ACDK_RETURN_INVALID_PARA;
        }
    }

    ACDK_LOGD("-");
    return err;
}

/*******************************************************************************
*
********************************************************************************/
MINT32 NSACDK::AcdkMain::init() {
    MINT32 err = ACDK_RETURN_NO_ERROR;
    MUINT32 width = 0, height = 0;

    ACDK_LOGD("+");

    //====== Set State ======

    m_eAcdkMainState = ACDK_MAIN_INIT;

    //======  Object Checking =====
    if (m_pAcdkMhalObj == NULL) {
        ACDK_LOGE("Null AcdkMhal Obj");
        err = ACDK_RETURN_NULL_OBJ;
        goto INIT_Exit;
    }

    // ======  Sensor Init and Get Sensor Info======

    err = sensorInit();
    if (err != ACDK_RETURN_NO_ERROR) {
        ACDK_LOGE("Sensor setting Fail. err(0x%x)", err);
        err = ACDK_RETURN_API_FAIL;
        goto INIT_Exit;
    }

    err = getSensorInfo();
    if (err != ACDK_RETURN_NO_ERROR) {
        ACDK_LOGE("getSensorInfo error(0x%x)", err);
        err = ACDK_RETURN_API_FAIL;
        goto INIT_Exit;
    }

    //====== Initialize AcdkMhal ======
    err = m_pAcdkMhalObj->acdkMhalInit();
    if (err != ACDK_RETURN_NO_ERROR) {
        ACDK_LOGE("acdkMhalInit Fail(0x%x)", err);
        goto INIT_Exit;
    }
    // ====== Get Debug Property ======

    g_acdkMainDebug =
        NSCam::Utils::Properties::property_get_int32(
                "vendor.camera.acdk.debug", 0);

    ACDK_LOGD("g_acdkMainDebug(%d)", g_acdkMainDebug);

    // ====== Set State ======

    acdkMainSetState(ACDK_MAIN_IDLE);

    ACDK_LOGD("-");
    return ACDK_RETURN_NO_ERROR;

INIT_Exit:

    if (m_pAcdkMhalObj) {
        m_pAcdkMhalObj->acdkMhalUninit();
    }

    // ====== Set State ======

    m_eAcdkMainState = ACDK_MAIN_NONE;

    ACDK_LOGD("Fail X");
    return err;
}

/*******************************************************************************
*
********************************************************************************/
MINT32 NSACDK::AcdkMain::uninit() {
    ACDK_LOGD("+");

    MINT32 err = ACDK_RETURN_NO_ERROR;

    // ====== Set State ======

    m_eAcdkMainState = ACDK_MAIN_UNINIT;

    // ====== AcdkMhal Uninit ======
    if (m_pAcdkMhalObj != NULL) {
        err = m_pAcdkMhalObj->acdkMhalUninit();
        if (err != ACDK_RETURN_NO_ERROR) {
            ACDK_LOGE("Faile to uninit acdkMhalUninit(0x%x)", err);
        }
    }

    if (m_pSensorHalObj != NULL) {
        m_pSensorHalObj->destroyInstance(mSensorCallerName);
        m_pSensorHalObj = NULL;
    }

    m_eAcdkMainState = ACDK_MAIN_NONE;

    ACDK_LOGD("-");

    return ACDK_RETURN_NO_ERROR;
}

/*******************************************************************************
*
********************************************************************************/
MINT32 NSACDK::AcdkMain::sensorInit() {
    ACDK_LOGD("+");

    MINT32  err = ACDK_RETURN_NO_ERROR;
    MINT32  index = 0, sensorFound = 0;
    MUINT   sensorNum;
    acdkMainSensorInfo_t camSensorInfo[8];
    NSCam::IHalSensorList* pHalSensorList;

    pHalSensorList = NSCam::IHalSensorList::get();
    pHalSensorList->searchSensors();
    sensorNum = pHalSensorList->queryNumberOfSensors();

    ACDK_LOGD("sensorNum:%d", sensorNum);  // debug
    // Get sensor information
    for (MUINT i = 0; i < sensorNum; i++) {
        auto deviceId = pHalSensorList->sensorIdx2PhyDeviceId(i);
        ACDK_LOGD("name:%s type:%d",
            pHalSensorList->queryDriverName(deviceId),
            pHalSensorList->queryType(deviceId));
        ACDK_LOGD("index:%d, SensorDevIdx:%d",
            i, pHalSensorList->querySensorDevIdx(deviceId));
        mSupportedSensorDev |= pHalSensorList->querySensorDevIdx(deviceId);
    }

    pHalSensorList->querySensorStaticInfo(NSCam::SENSOR_DEV_MAIN,
                                            &sensorStaticInfo[0]);
    ACDK_LOGD("Main preview width = %d, height = %d\n",
        sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_NORMAL_PREVIEW]
            .cropInfo.w2_tg_size,
        sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_NORMAL_PREVIEW]
            .cropInfo.h2_tg_size);

    if (sensorNum > 0) {
        sensorFound = 1;
    }

    ACDK_LOGD("mSupportedSensorDev:0x%x", mSupportedSensorDev);

    // set each sensor type info
    if (mSupportedSensorDev & NSCam::SENSOR_DEV_MAIN) {
        camSensorInfo[index].facing  = 0;    // back
        camSensorInfo[index].devType = NSCam::SENSOR_DEV_MAIN;
        ++index;
    }

    if (mSupportedSensorDev & NSCam::SENSOR_DEV_SUB) {
        camSensorInfo[index].facing  = 1;   // front
        camSensorInfo[index].devType = NSCam::SENSOR_DEV_SUB;
        // subIndex = index;
        ++index;
    }

    /*
    if (mSupportedSensorDev & SENSOR_DEV_ATV) {
        camSensorInfo[index].facing  = 0;
        camSensorInfo[index].devType = SENSOR_DEV_ATV;
        ++index;
    }*/

    if (mSupportedSensorDev & NSCam::SENSOR_DEV_MAIN_2) {
        camSensorInfo[index].facing  = 0;
        camSensorInfo[index].devType = NSCam::SENSOR_DEV_MAIN_2;
        ++index;
    }

    if (mSupportedSensorDev & NSCam::SENSOR_DEV_MAIN_3) {
        camSensorInfo[index].facing  = 0;
        camSensorInfo[index].devType = NSCam::SENSOR_DEV_MAIN_3;
        ++index;
    }

    if (mSupportedSensorDev & NSCam::SENSOR_DEV_MAIN_4) {
        camSensorInfo[index].facing  = 0;
        camSensorInfo[index].devType = NSCam::SENSOR_DEV_MAIN_4;
        ++index;
    }

    if (mSupportedSensorDev & NSCam::SENSOR_DEV_SUB_2) {
        camSensorInfo[index].facing  = 1;  // front
        camSensorInfo[index].devType = NSCam::SENSOR_DEV_SUB_2;
        // subIndex = index;
        ++index;
    }

    // set Main as default
    if (mSensorDev == NSCam::SENSOR_DEV_NONE) {
        mSensorDev = NSCam::SENSOR_DEV_MAIN;
        mSensorVFlip = 0;
        mSensorHFlip = 0;
    }

    // set current sensor type
    for (MINT32 i = 0; i < index; ++i) {
        if (camSensorInfo[i].devType == mSensorDev) {
            sensorFound = 1;
            break;
        }
    }

    if (sensorFound == 0) {
        ACDK_LOGE("sensor not found");
        err = ACDK_RETURN_INVALID_SENSOR;
        goto sensorInitExit;
    } else {
        setSrcDev(mSensorDev);

        ACDK_LOGD("mSensorDev   = %d", mSensorDev);
        ACDK_LOGD("mSensorVFlip = %d", mSensorVFlip);
        ACDK_LOGD("mSensorHFlip = %d", mSensorHFlip);
    }

    // Open sensor device
    msensorArray[0] = 0xff;

    for (MUINT i = 0; i < sensorNum; i++) {
        if (pHalSensorList->querySensorDevIdx(i)
                == static_cast<MUINT32>(mSensorDev)) {
            msensorArray[0] = i;
            mSensorIndex = i;
            break;
        }
    }

    ACDK_LOGD("mSensorIndex = %d", mSensorIndex);
    if (msensorArray[0] == 0xff) {
       ACDK_LOGE("Sensor Not found");
       err = ACDK_RETURN_INVALID_SENSOR;
       goto sensorInitExit;
    }

    // ====== Sensor Init======
    // set current sensor device
    m_pSensorHalObj = pHalSensorList->createSensor(
        mSensorCallerName, 1, &msensorArray[0]);

    if (m_pSensorHalObj == NULL) {
       ACDK_LOGE("m_pSensorHalObj is NULL");
       err = ACDK_RETURN_NULL_OBJ;
       goto sensorInitExit;
    }

    mSensorInit = MTRUE;

    // Get used preview width / height
    pHalSensorList->querySensorStaticInfo(mSensorDev, &sensorStaticInfo[0]);
    // sensor support mode number
    mSensorModeNum = sensorStaticInfo[0].SensorModeNum;

sensorInitExit:

    ACDK_LOGD("-");
    return err;
}

/*******************************************************************************
*
********************************************************************************/
MINT32 NSACDK::AcdkMain::getSensorInfo() {
    ACDK_LOGD("+");

    MINT32 err = ACDK_RETURN_NO_ERROR;

    //====== Check Object ======

    if (m_pSensorHalObj == NULL) {
        ACDK_LOGE("m_pSensorHalObj is NULL");
        err = ACDK_RETURN_NULL_OBJ;
        goto getSensorInfoExit;
    }

    //====== Get Sensor Info ======
    // get preview range
    mSensorResolution.SensorWidth[0]
        = sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_NORMAL_PREVIEW]
            .cropInfo.w2_tg_size;
    mSensorResolution.SensorHeight[0]
        = sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_NORMAL_PREVIEW]
            .cropInfo.h2_tg_size;
    // get sensor full range
    mSensorResolution.SensorWidth[1]
        = sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_NORMAL_CAPTURE]
            .cropInfo.w2_tg_size;
    mSensorResolution.SensorHeight[1]
        = sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_NORMAL_CAPTURE]
            .cropInfo.h2_tg_size;
    // get sensor video range
    mSensorResolution.SensorWidth[2]
        = sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_NORMAL_VIDEO]
            .cropInfo.w2_tg_size;
    mSensorResolution.SensorHeight[2]
        = sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_NORMAL_VIDEO]
            .cropInfo.h2_tg_size;
    // get sensor video1 range
    mSensorResolution.SensorWidth[3]
        = sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_HIGHSPEED_VIDEO]
            .cropInfo.w2_tg_size;
    mSensorResolution.SensorHeight[3]
        = sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_HIGHSPEED_VIDEO]
            .cropInfo.h2_tg_size;
    // get sensor video2 range
    mSensorResolution.SensorWidth[4]
        = sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_SLIM_VIDEO]
            .cropInfo.w2_tg_size;
    mSensorResolution.SensorHeight[4]
        = sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_SLIM_VIDEO]
            .cropInfo.h2_tg_size;
    // get sensor video3 range
    mSensorResolution.SensorWidth[5]
        = sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_CUSTOM1]
            .cropInfo.w2_tg_size;
    mSensorResolution.SensorHeight[5]
        = sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_CUSTOM1]
            .cropInfo.h2_tg_size;
    // get sensor video4 range
    mSensorResolution.SensorWidth[6]
        = sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_CUSTOM2]
            .cropInfo.w2_tg_size;
    mSensorResolution.SensorHeight[6]
        = sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_CUSTOM2]
            .cropInfo.h2_tg_size;
    // get sensor video5 range
    mSensorResolution.SensorWidth[7]
        = sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_CUSTOM3]
            .cropInfo.w2_tg_size;
    mSensorResolution.SensorHeight[7]
        = sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_CUSTOM3]
            .cropInfo.h2_tg_size;
    // get sensor video6 range
    mSensorResolution.SensorWidth[8]
        = sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_CUSTOM4]
            .cropInfo.w2_tg_size;
    mSensorResolution.SensorHeight[8]
        = sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_CUSTOM4]
            .cropInfo.h2_tg_size;
    // get sensor video7 range
    mSensorResolution.SensorWidth[9]
        = sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_CUSTOM5]
            .cropInfo.w2_tg_size;
    mSensorResolution.SensorHeight[9]
        = sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_CUSTOM5]
            .cropInfo.h2_tg_size;
    // get RAW or YUV
    mSensorType = sensorStaticInfo[0].sensorType;

    // get sernsor orientation angle
    mSensorOrientation
        = sensorStaticInfo[0].orientationAngle;
    // get sensor format info
    mSensorFormatInfo.u4BitDepth
        = sensorStaticInfo[0].rawSensorBit;
    mSensorFormatInfo.u4Order
        = sensorStaticInfo[0].sensorFormatOrder;

    // get sensor test pattern checksum value
    /*
    err = m_pSensorHalObj->sendCommand( mSensorDev,
                                        SENSOR_CMD_GET_TEST_PATTERN_CHECKSUM_VALUE,
                                        (MUINTPTR)&mGetCheckSumValue,
                                        0,
                                        0);
    if (err != ACDK_RETURN_NO_ERROR) {
        ACDK_LOGE("SENSOR_CMD_GET_TEST_PATTERN_CHECKSUM_VALUE fail(0x%x)",err);
        err = ACDK_RETURN_API_FAIL;
        goto getSensorInfoExit;
    }*/

    ACDK_LOGD("mSensorDev(%d)", mSensorDev);
    ACDK_LOGD("1-RAW,2-YUV(%d)", mSensorType);
    ACDK_LOGD("preview size : w(%u),h(%u)",
        mSensorResolution.SensorWidth[0],
        mSensorResolution.SensorHeight[0]);
    ACDK_LOGD("full size    : w(%u),h(%u)",
        mSensorResolution.SensorWidth[1],
        mSensorResolution.SensorHeight[1]);
    ACDK_LOGD("video size   : w(%u),h(%u)",
        mSensorResolution.SensorWidth[2],
        mSensorResolution.SensorHeight[2]);
    ACDK_LOGD("video1 size  : w(%u),h(%u)",
        mSensorResolution.SensorWidth[3],
        mSensorResolution.SensorHeight[3]);
    ACDK_LOGD("video2 size  : w(%u),h(%u)",
        mSensorResolution.SensorWidth[4],
        mSensorResolution.SensorHeight[4]);
    ACDK_LOGD("video3 size  : w(%u),h(%u)",
        mSensorResolution.SensorWidth[5],
        mSensorResolution.SensorHeight[5]);
    ACDK_LOGD("video4 size  : w(%u),h(%u)",
        mSensorResolution.SensorWidth[6],
        mSensorResolution.SensorHeight[6]);
    ACDK_LOGD("video5 size  : w(%u),h(%u)",
        mSensorResolution.SensorWidth[7],
        mSensorResolution.SensorHeight[7]);
    ACDK_LOGD("video6 size  : w(%u),h(%u)",
        mSensorResolution.SensorWidth[8],
        mSensorResolution.SensorHeight[8]);
    ACDK_LOGD("video7 size  : w(%u),h(%u)",
        mSensorResolution.SensorWidth[9],
        mSensorResolution.SensorHeight[9]);
    ACDK_LOGD("bit depth(%u)", mSensorFormatInfo.u4BitDepth);
    ACDK_LOGD("isPacked(%u)", mSensorFormatInfo.u4IsPacked);
    ACDK_LOGD("color order(%u)", mSensorFormatInfo.u4Order);
    // ACDK_LOGD("Checksum value(0x%x)", mGetCheckSumValue);

getSensorInfoExit:

    ACDK_LOGD("-");

    return err;
}

/******************************************************************************
*
*******************************************************************************/
MINT32 NSACDK::AcdkMain::sensorFormatSetting(MUINT32 mode, MUINT32 &FormatType,
            MUINT32 &imgFormat, MUINT32 &imgSize, MUINT32*imgStride) {
    ACDK_LOGD("+");

    MUINT32 tempWidth, tempHeight, tempRAWPixelByte = 0;
    MUINT32 tempSize, tempFormat, widthAlign = 0;
    MUINT32 stride_BYTE = 0;

    //====== Mode Setting ======
    setDimension(mode, tempWidth, tempHeight);
    widthAlign = tempWidth;

    return ACDK_RETURN_NO_ERROR;
}

/*******************************************************************************
*
********************************************************************************/
MINT32 NSACDK::AcdkMain::startPreview(Func_CB prvCb) {
    ACDK_LOGD("+");

    UNUSED(prvCb);
    MINT32 err = ACDK_RETURN_NO_ERROR;
    MUINT32 sensorStride[3] = {0};
    MUINT32 sensor_mode = CAPTURE_MODE;
    NSCam::IHalSensor::ConfigParam configParam[1];

    // ====== Check and Set State ======

    err = stateMgr(ACDK_MAIN_PREVIEW);
    if (err == ACDK_RETURN_ERROR_STATE) {
        ACDK_LOGD("warning: redundent command. protect!!");
        return ACDK_RETURN_NO_ERROR;
    } else if (err != ACDK_RETURN_NO_ERROR) {
        ACDK_LOGE("stateMgr fail(0x%x)", err);
        return err;
    }

    acdkMainSetState(ACDK_MAIN_PREVIEW);

    // ====== Preview Parameter Setting ======
    memset(&mAcdkMhalPrvParam, 0, sizeof(NSAcdkMhal::acdkMhalPrvParam_t));

    // preview param setting
    mAcdkMhalPrvParam.sensorID          = mSensorDev;  // Main/ sub/ Main2
    mAcdkMhalPrvParam.sensorIndex       = mSensorIndex;  // Sensor Index
    mAcdkMhalPrvParam.acdkMainObserver  = acdkObserver(cameraCallback, this);
    mAcdkMhalPrvParam.testPatternEn     = mTestPatternOut;
    mAcdkMhalPrvParam.pHalSensorObj     = m_pSensorHalObj;
    mAcdkMhalPrvParam.sensorDev         = mSensorDev;

    ACDK_LOGD("sensorID        = %d", (MINT32)mAcdkMhalPrvParam.sensorID);

    // ====== AcdkMhal PreviewStart ======
    if (mIsISPEng == 0) {
        MUINT32 sizeimage;
        MUINT32 stride;
        err = m_pAcdkMhalObj->acdkMhalPreviewStart(&mAcdkMhalPrvParam,
                mGetCheckSumValue, sizeimage, stride);
        ACDK_LOGD("sizeimage(%d) stride(%d)", sizeimage, stride);
        mAcdkMhalPrvParam.stride = stride;
        sal_mem = new MGR_SAL();
        sal_mem->createMemBuf(sizeimage, 1, &mCapIMemInfo);
    }

    if (err != ACDK_RETURN_NO_ERROR) {
        ACDK_LOGE("preview start fail(err=0x%x)", err);
        err = ACDK_RETURN_API_FAIL;
    }

startPreviewExit:

    ACDK_LOGD("-");

    return err;
}

/*****************************************************************************
*
******************************************************************************/
MINT32 NSACDK::AcdkMain::stopPreview() {
    MINT32 err = ACDK_RETURN_NO_ERROR;

    ACDK_LOGD("+");

    // ====== AcdkMhal PreviewStop ======

    if (mIsISPEng == 0) {
        err = m_pAcdkMhalObj->acdkMhalPreviewStop();
    }

    if (err != ACDK_RETURN_NO_ERROR) {
        ACDK_LOGE("stopPreview Fail(err=0x%x)", err);
        err = ACDK_RETURN_API_FAIL;
    }
    // ====== Set State ======

    acdkMainSetState(ACDK_MAIN_IDLE);

    ACDK_LOGD("-");
    return err;
}

/*******************************************************************************
*
********************************************************************************/

MINT32 NSACDK::AcdkMain::queryRAWImgFormatInfo(MUINT32 const imgFmt,
                MUINT32 u4ImgWidth, MUINT32 &u4Stride, MUINT32 &pixel_byte) {
    MUINT32 stride = u4Stride;

    ACDK_LOGD(
        "imgFmt(0x%x), u4ImgWidth(%u), u4Stride(%u), pixel_byte(%u)",
        imgFmt, u4ImgWidth, u4Stride, pixel_byte);

    if (u4ImgWidth % 2 || u4Stride % 2) {
        ACDK_LOGE("width and stride should be even number");
    }

    switch (imgFmt) {
    case NSCam::eImgFmt_BAYER8 :   // = 0x0001,   // Bayer format, 8-bit
        pixel_byte = 1 << PIXEL_BYTE_FP;
        break;
    case NSCam::eImgFmt_BAYER10 :  // = 0x0002,   // Bayer format, 10-bit
        pixel_byte = (5 << PIXEL_BYTE_FP) >> 2;  // 4 pixels-> 5 bytes, 1.25

        if (stride % 8) {
            stride = stride + 8 - (stride % 8);
        }

        if (u4Stride < stride) {
            ACDK_LOGE("RAW10 STRIDE SHOULD BE MULTIPLE OF 8(%u)->(%u)",
                       u4Stride, stride);
        }
        break;
    case NSCam::eImgFmt_BAYER12 :   // = 0x0004,   // Bayer format, 12-bit
        pixel_byte = (3 << PIXEL_BYTE_FP) >> 1;  // 2 pixels-> 3 bytes, 1.5

        if (stride % 4) {
            stride = stride + 4 - (stride % 4);
        }

        if (u4Stride < stride) {
            ACDK_LOGD(
                "RAW12 STRIDE SHOULD BE MULTIPLE OF 4(%u)->(%u)",
                u4Stride, stride);
        }
        break;
    default:
        ACDK_LOGE("NOT SUPPORT imgFmt(%u)", imgFmt);
        return ACDK_RETURN_INVALID_PARA;
    }

    u4Stride = stride;
    ACDK_LOGD(
        "X:imgFmt(0x%x), u4ImgWidth(%u), u4Stride(%u), pixel_byte(%u)",
        imgFmt, u4ImgWidth, u4Stride, pixel_byte);
    return ACDK_RETURN_NO_ERROR;
}

/*******************************************************************************
*
********************************************************************************/
MINT32 NSACDK::AcdkMain::GetPureRaw(
                MUINT32 const mode,
                MUINT32 const imgType,
                Func_CB const capCb,
                MUINT32 const width,
                MUINT32 const height,
                MUINT32 const captureCnt,
                MINT32  const isSaveImg) {
    ACDK_LOGD("+");

    // ====== Local Variable ======

    MINT32 err = ACDK_RETURN_NO_ERROR;
    MUINT32 sensorScenarioId;
    MUINT32 rawType = 0;
    MUINT32 rawBit = 10;

    // ====== Check State ======
    UNUSED(rawType);
    UNUSED(rawBit);
    UNUSED(width);
    UNUSED(height);
    UNUSED(captureCnt);
    UNUSED(isSaveImg);
    err = stateMgr(ACDK_MAIN_CAPTURE);
    if (err == ACDK_RETURN_ERROR_STATE) {
        ACDK_LOGD("warning: redundent command. protect!!");
        return ACDK_RETURN_NO_ERROR;
    } else if (err != ACDK_RETURN_NO_ERROR) {
        ACDK_LOGE("stateMgr fail(0x%x)", err);
        return err;
    }

    ACDK_LOGD("mCapWidth(%u),mCapHeight(%u)",
        mCapWidth, mCapHeight);

    // sensor scenario
    setScenario(mode, sensorScenarioId);

    ACDK_LOGD("mode(%u),sensorScenarioId(%u)", mode, sensorScenarioId);

    // ====== AF ======
    err = m_pAcdkMhalObj->acdkMhalCaptureStart(NULL);   // do AF
    if (err != ACDK_RETURN_NO_ERROR) {
        ACDK_LOGE("m_pAcdkMhalObj->acdkMhalCaptureStart(err=0x%x)", err);
        return ACDK_RETURN_API_FAIL;
    }

    // ====== Precapture Process ======

    // Do pre capture before stop preview, for 3A
    ACDK_LOGD("change to precapture state");

    err = m_pAcdkMhalObj->acdkMhalPreCapture();
    if (err != ACDK_RETURN_NO_ERROR) {
        ACDK_LOGE("m_pAcdkMhalObj->acdkMhalPreCapture fail err(0x%x)", err);
        return ACDK_RETURN_API_FAIL;
    }

    ACDK_LOGD("wait readyForCap");

    while (m_pAcdkMhalObj->acdkMhalReadyForCap() == MFALSE) {
        usleep(200);
    }

    // ====== Stop Preview ======

    ACDK_LOGD("stop preview");

    memcpy(reinterpret_cast<MUINT8*>(mCapIMemInfo.virtAddr), PureRaw_BufAddr
                , mCapIMemInfo.size);

    err = stopPreview();
    if (err != ACDK_RETURN_NO_ERROR) {
        ACDK_LOGE("stopPreview fail, err(0x%x)", err);
        return ACDK_RETURN_API_FAIL;
    }


    // AcdkMhal
    m_pAcdkMhalObj->acdkMhalSetState(NSAcdkMhal::ACDK_MHAL_CAPTURE);

    // AcdkMain
    acdkMainSetState(ACDK_MAIN_CAPTURE);

    // ===== Set ISP Tuning Parameter and AE Capture Mode ======
    ACDK_LOGD("mCapWidth(%u),mCapHeight(%u)", mCapWidth, mCapHeight);

    // sensor scenario
    setScenario(mode, sensorScenarioId);

    ACDK_LOGD("mode(%u),sensorScenarioId(%u)", mode, sensorScenarioId);
    // ====== Set to Capture State =====

    mCapType = imgType;
    ACDK_LOGD("mCapType(0x%x)", mCapType);

    if (1) {
        ImageBufInfo acdkCapInfo;
        acdkCapInfo.eImgType = (eACDK_CAP_FORMAT)mCapType;
        // PURE_RAW8_TYPE =0x04, PURE_RAW10_TYPE = 0x08
        // PURE_RAW10_TYPE = 0x10, PROCESSED_RAW10_TYPE = 0x20
        if (mCapType & 0x3C) {
            if (mSensorType == NSCam::SENSOR_TYPE_YUV) {
                acdkCapInfo.eImgType            = YUV_TYPE;
                acdkCapInfo.imgBufInfo.bufAddr  =
                    reinterpret_cast<MUINT8*>(mCapIMemInfo.virtAddr);
                setDimension(mode, acdkCapInfo.imgBufInfo.imgWidth,
                                acdkCapInfo.imgBufInfo.imgHeight);

                switch (mSensorFormatInfo.u4Order) {
                    case SENSOR_OUTPUT_FORMAT_UYVY :
                    case SENSOR_OUTPUT_FORMAT_CbYCrY :
                            acdkCapInfo.imgBufInfo.imgFmt = YUVFmt_UYVY;
                        break;
                    case SENSOR_OUTPUT_FORMAT_VYUY :
                    case SENSOR_OUTPUT_FORMAT_CrYCbY :
                            acdkCapInfo.imgBufInfo.imgFmt = YUVFmt_VYUY;
                        break;
                    case SENSOR_OUTPUT_FORMAT_YUYV :
                    case SENSOR_OUTPUT_FORMAT_YCbYCr :
                            acdkCapInfo.imgBufInfo.imgFmt = YUVFmt_YUY2;
                        break;
                    case SENSOR_OUTPUT_FORMAT_YVYU :
                    case SENSOR_OUTPUT_FORMAT_YCrYCb :
                            acdkCapInfo.imgBufInfo.imgFmt = YUVFmt_YVYU;
                        break;
                    default : acdkCapInfo.imgBufInfo.imgFmt = YUVFmt_Unknown;
                              ACDK_LOGE("unknown YUV type(0x%x)",
                                        mSensorFormatInfo.u4Order);
                }
                acdkCapInfo.imgBufInfo.imgSize =
                            acdkCapInfo.imgBufInfo.imgWidth*
                            acdkCapInfo.imgBufInfo.imgHeight*2;
                ACDK_LOGD("YUVImg.bufAddr     = %p",
                            acdkCapInfo.imgBufInfo.bufAddr);
                ACDK_LOGD("YUVImg.imgWidth    = %u",
                            acdkCapInfo.imgBufInfo.imgWidth);
                ACDK_LOGD("YUVImg.imgHeight   = %u",
                            acdkCapInfo.imgBufInfo.imgHeight);
                ACDK_LOGD("YUVImg.imgSize     = %u",
                            acdkCapInfo.imgBufInfo.imgSize);
                ACDK_LOGD("YUVImg.imgFmt      = %d",
                            acdkCapInfo.imgBufInfo.imgFmt);
            } else {
                MINT32 qret = ACDK_RETURN_NO_ERROR;
                MUINT32 widthAlign, tempFmt = 0;
                MUINT32 tempRAWPixelByte = 0;
                MUINT32 stride_BYTE = 0;

                // NormalPipe_QueryInfo qry;

                setDimension(mode,
                            acdkCapInfo.RAWImgBufInfo.imgWidth,
                            acdkCapInfo.RAWImgBufInfo.imgHeight);

                tempFmt = _MAP_BDPTH_TO_IMGFMT(mSensorFormatInfo.u4BitDepth);

                widthAlign = acdkCapInfo.RAWImgBufInfo.imgWidth;

                qret = queryRAWImgFormatInfo(
                            tempFmt,
                            acdkCapInfo.RAWImgBufInfo.imgWidth,
                            widthAlign,
                            tempRAWPixelByte);
                if (qret != ACDK_RETURN_NO_ERROR) {
                    ACDK_LOGE("queryRAWImgFormatInfo fail");
                }

                acdkCapInfo.bufXSizeByte =
                  (acdkCapInfo.RAWImgBufInfo.imgWidth * tempRAWPixelByte) / 4;
                acdkCapInfo.bufStrideByte = mAcdkMhalPrvParam.stride;
                ACDK_LOGD("mAcdkMhalPrvParam.stride = %u",
                                    mAcdkMhalPrvParam.stride);

                acdkCapInfo.RAWImgBufInfo.bufAddr   =
                    reinterpret_cast<MUINT8*>(mCapIMemInfo.virtAddr);
                acdkCapInfo.RAWImgBufInfo.imgSize   = mCapIMemInfo.size;
                acdkCapInfo.RAWImgBufInfo.isPacked  = MTRUE;

                acdkCapInfo.RAWImgBufInfo.bitDepth  =
                                    mSensorFormatInfo.u4BitDepth;
                acdkCapInfo.RAWImgBufInfo.eColorOrder =
                                    (eRAW_ColorOrder)mSensorFormatInfo.u4Order;

                ACDK_LOGD("RAWImg.bufAddr     = %p",
                                    acdkCapInfo.RAWImgBufInfo.bufAddr);
                ACDK_LOGD("RAWImg.bitDepth    = %u",
                                    acdkCapInfo.RAWImgBufInfo.bitDepth);
                ACDK_LOGD("RAWImg.imgWidth    = %u",
                                    acdkCapInfo.RAWImgBufInfo.imgWidth);
                ACDK_LOGD("RAWImg.imgHeight   = %u",
                                    acdkCapInfo.RAWImgBufInfo.imgHeight);
                ACDK_LOGD("RAWImg.imgSize     = %u",
                                    acdkCapInfo.RAWImgBufInfo.imgSize);
                ACDK_LOGD("RAWImg.isPacked    = %u",
                                    acdkCapInfo.RAWImgBufInfo.isPacked);
                ACDK_LOGD("RAWImg.eColorOrder = %u",
                                    acdkCapInfo.RAWImgBufInfo.eColorOrder);
                ACDK_LOGD("RAWImg.bufXSizeByte = %u",
                                    acdkCapInfo.bufXSizeByte);
                ACDK_LOGD("RAWImg.bufStrideByte = %u",
                                    acdkCapInfo.bufStrideByte);
            }

            MINT32 dumpEnable = NSCam::Utils::Properties::property_get_int32(
                                    "vendor.camera.acdkdump.enable", 0);
            if (dumpEnable == 4) {
                char szFileName[256];
                MINT32 i4WriteCnt = 0;
                if (mSensorType == NSCam::SENSOR_TYPE_YUV) {  // YUV
                    if (snprintf(szFileName, sizeof(szFileName),
                                    "%s/acdkCapPureRaw.yuv", MEDIA_PATH) < 0) {
                        ACDK_LOGE("[Error] %s: snprintf failed\n", __func__);
                    }
                } else {
                    if (snprintf(szFileName, sizeof(szFileName),
                                    "%s/acdkCapPureRaw.raw", MEDIA_PATH) < 0) {
                        ACDK_LOGE("[Error] %s: snprintf failed\n", __func__);
                    }
                }

                // ====== Write RAW Data ======

                FILE *pFp = fopen(szFileName, "wb");

                if (NULL == pFp) {
                    ACDK_LOGE("Can't open file to save image");
                    return ACDK_RETURN_NULL_OBJ;
                }
                if (mSensorType == NSCam::SENSOR_TYPE_YUV)
                    i4WriteCnt = fwrite(
                        reinterpret_cast<void*>(
                            acdkCapInfo.imgBufInfo.bufAddr),
                        1,
                        acdkCapInfo.imgBufInfo.imgSize,
                        pFp);
                else
                    i4WriteCnt = fwrite(
                        reinterpret_cast<void*>(
                            acdkCapInfo.RAWImgBufInfo.bufAddr),
                        1,
                        acdkCapInfo.RAWImgBufInfo.imgSize,
                        pFp);

                if (i4WriteCnt <= 0) {
                    ACDK_LOGE("[Error] %s: fwrite failed\n", __func__);
                }

                if (fflush(pFp)) {
                    ACDK_LOGE("[Error] %s: fflush failed\n", __func__);
                }

                if (0 != fsync(fileno(pFp))) {
                    ACDK_LOGE("fync fail");
                    if (fclose(pFp)) {
                        ACDK_LOGE("[Error] %s: fclose failed\n", __func__);
                    }
                    return ACDK_RETURN_API_FAIL;
                }

                ACDK_LOGD("Save image file name:%s", szFileName);
                if (fclose(pFp)) {
                    ACDK_LOGE("[Error] %s: fclose failed\n", __func__);
                }
            }
        }
        capCb(&acdkCapInfo);
    }

    // ====== Uninit and Release ======
    if (mCapIMemInfo.virtAddr != 0) {
        sal_mem->destroyMemBuf(1, &mCapIMemInfo);
        mCapIMemInfo.size = 0;
        mCapIMemInfo.virtAddr = mCapIMemInfo.phyAddr = NULL;
        mCapIMemInfo.memID = -5;
    }
    delete sal_mem;
    sal_mem = NULL;

    // ====== Stop Capture ======

    err = m_pAcdkMhalObj->acdkMhalCaptureStop();
    if (err != ACDK_RETURN_NO_ERROR) {
        ACDK_LOGE("m_pAcdkMhalObj->acdkMhalCaptureStop(err=0x%x)", err);
        return ACDK_RETURN_API_FAIL;
    }

    // ====== Set to IDLE State ======

    // AcdkMhak
    m_pAcdkMhalObj->acdkMhalSetState(NSAcdkMhal::ACDK_MHAL_IDLE);

    // AcdkMain
    acdkMainSetState(ACDK_MAIN_IDLE);

    ACDK_LOGD("-");
    return err;
}
/*******************************************************************************
*
********************************************************************************/
MINT32 NSACDK::AcdkMain::takePicture(
                MUINT32 const mode,
                MUINT32 const imgType,
                Func_CB const capCb,
                MUINT32 const width,
                MUINT32 const height,
                MUINT32 const captureCnt,
                MINT32  const isSaveImg) {
    MINT32 err = ACDK_RETURN_NO_ERROR;

    UNUSED(mode);
    UNUSED(imgType);
    UNUSED(capCb);
    UNUSED(width);
    UNUSED(height);
    UNUSED(captureCnt);
    UNUSED(isSaveImg);

    return err;
}
/*******************************************************************************
*
********************************************************************************/
MINT32 NSACDK::AcdkMain::getFrameCnt(MUINT32 &frameCnt) {
    frameCnt = mFrameCnt;
    return ACDK_RETURN_NO_ERROR;
}

/*******************************************************************************
*
********************************************************************************/
MINT32 NSACDK::AcdkMain::setSrcDev(MINT32 srcDev) {
    ACDK_LOGD("srcDev(%d)", srcDev);

    MINT32 err = ACDK_RETURN_NO_ERROR;

    // ====== Switch sensor ======

    switch (srcDev) {
        case NSCam::SENSOR_DEV_MAIN :
            mSensorDev = NSCam::SENSOR_DEV_MAIN;
            mSensorVFlip = 0;
            mSensorHFlip = 0;
            break;
        case NSCam::SENSOR_DEV_SUB :
            mSensorDev = NSCam::SENSOR_DEV_SUB;
            mSensorVFlip = 0;
            mSensorHFlip = 1;
            break;
        // case SENSOR_DEV_ATV :
        //    mSensorDev = SENSOR_DEV_ATV;
        //    mSensorVFlip = 0;
        //    mSensorHFlip = 0;
        //    break;
        case NSCam::SENSOR_DEV_MAIN_2 :
            mSensorDev = NSCam::SENSOR_DEV_MAIN_2;
            mSensorVFlip = 0;
            mSensorHFlip = 0;
            break;
        case NSCam::SENSOR_DEV_MAIN_3 :
            mSensorDev = NSCam::SENSOR_DEV_MAIN_3;
            mSensorVFlip = 0;
            mSensorHFlip = 0;
            break;
        case NSCam::SENSOR_DEV_MAIN_4 :
            mSensorDev = NSCam::SENSOR_DEV_MAIN_4;
            mSensorVFlip = 0;
            mSensorHFlip = 0;
            break;
        case NSCam::SENSOR_DEV_SUB_2 :
            mSensorDev = NSCam::SENSOR_DEV_SUB_2;
            mSensorVFlip = 0;
            mSensorHFlip = 1;
            break;
        default:
            ACDK_LOGE("wrong mSensorDev = %d", srcDev);
            err = ACDK_RETURN_INVALID_SENSOR;
    }

    // ====== Get Sensro Info ======

    if (mSensorInit == MTRUE) {
        err = getSensorInfo();
        if (err != ACDK_RETURN_NO_ERROR) {
            ACDK_LOGE("getSensorInfo error(0x%x)", err);
            err = ACDK_RETURN_API_FAIL;
        }
    }

    ACDK_LOGD("-");
    return err;
}

/******************************************************************************
*
*******************************************************************************/
void NSACDK::AcdkMain::cameraCallback(void* param) {
    ACDK_LOGD_DYN(g_acdkMainDebug, "+");

    acdkCBInfo * const pCBInfo = reinterpret_cast<acdkCBInfo*>(param);
    if (!pCBInfo) {
        ACDK_LOGE("NULL pCBInfo");
        return;
    }

    AcdkMain * const _This = reinterpret_cast<AcdkMain*>(pCBInfo->mCookie);
    if (!_This) {
        ACDK_LOGE("NULL AcdkMain");
        return;
    }

    acdkCallbackParam_t acdkCbParam;
    acdkCbParam.type     = pCBInfo->mType;
    acdkCbParam.addr     = pCBInfo->mAddr;

    _This->dispatchCallback(&acdkCbParam);

     ACDK_LOGD_DYN(g_acdkMainDebug, "-");
}


/*******************************************************************************
*
********************************************************************************/
void NSACDK::AcdkMain::dispatchCallback(void *param) {
    ACDK_LOGD_DYN(g_acdkMainDebug, "+");

    MINT32 err = ACDK_RETURN_NO_ERROR;
    acdkCallbackParam_t *pcbParam =
        reinterpret_cast<acdkCallbackParam_t *>(param);

    switch (pcbParam->type) {
        case ACDK_CB_PREVIEW :  // 0x1
            ACDK_LOGD_DYN(g_acdkMainDebug, "Preview Callback");
            err = handlePreviewCB(pcbParam);
            break;
        default :
            err =  ACDK_RETURN_INVALID_PARA;
            break;
    }

    if (err != ACDK_RETURN_NO_ERROR) {
        ACDK_LOGE("CB(%d),err(0x%x)", (MINT32)pcbParam->type, err);
    }

    ACDK_LOGD_DYN(g_acdkMainDebug, "-");
}

/*******************************************************************************
*
********************************************************************************/
MINT32 NSACDK::AcdkMain::handlePreviewCB(MVOID *param) {
    acdkCallbackParam_t *pCBParam =
        reinterpret_cast<acdkCallbackParam_t *>(param);
    MINT32 err = ACDK_RETURN_NO_ERROR;
#if 0  // todo: skip dump flow
    MUINT8* pVirBufin  = NULL;
#endif

    ACDK_LOGD_DYN(g_acdkMainDebug, "+");

    mFrameCnt++;
#if 0  // todo: skip dump flow
    pVirBufin = pCBParam->addr1;
#endif

    PureRaw_BufAddr = pCBParam->addr;

    ACDK_LOGD("addr(%p)", pCBParam->addr);

#if 0  // todo: skip dump flow
    do {
        MINT32 dumpEnable;

        dumpEnable = NSCam::Utils::Properties::property_get_int32(
                                    "vendor.camera.acdkdump.enable", 0);
        if (dumpEnable == 2 || dumpEnable == 3) {
            char szFileName[256];
            MINT32 i4WriteCnt = 0;

            ACDK_LOGD("dump prv VA(%p)", pVirBufin);

            if (snprintf(szFileName, sizeof(szFileName), \
                        "%s/acdkPrv2_%dx%d_%d.yuy2", \
                        MEDIA_PATH, mPrvWidth, mPrvHeight, mFrameCnt) < 0) {
                ACDK_LOGE("[Error] %s: snprintf failed\n", __func__);
            }

            FILE *pFp = fopen(szFileName, "wb");

            if (NULL == pFp) {
                ACDK_LOGE("Can't open file to save image");
            } else {
                i4WriteCnt = fwrite(pVirBufin, 1,
                                mSurfaceIMemInfo[mSurfaceIndex].size, pFp);
                if (i4WriteCnt <= 0) {
                    ACDK_LOGE("[Error] %s: fwrite failed\n", __func__);
                }

                if (fflush(pFp)) {
                    ACDK_LOGE("[Error] %s: fflush failed\n", __func__);
                }

                if (0 != fsync(fileno(pFp))) {
                    ACDK_LOGE("fync fail");
                }

                if (fclose(pFp)) {
                    ACDK_LOGE("[Error] %s: fclose failed\n", __func__);
                }

                ACDK_LOGD("Save image file name:%s, w(%d), h(%d)",
                                szFileName, mPrvWidth, mPrvHeight);
            }
        }
    } while (0);
#endif

    ACDK_LOGD_DYN(g_acdkMainDebug, "-");

    return ACDK_RETURN_NO_ERROR;
}

/*******************************************************************************
*Functionality : take care of command and used as API for upper layer
********************************************************************************/
MINT32 NSACDK::AcdkMain::sendcommand(
                MUINT32 const a_u4Ioctl,
                MUINT8        *puParaIn,
                MUINT32 const u4ParaInLen,
                MUINT8        *puParaOut,
                MUINT32 const u4ParaOutLen,
                MUINT32       *pu4RealParaOutLen
) {
    MINT32 err = ACDK_RETURN_NO_ERROR;

    ACDK_LOGD("cmd(0x%x)", a_u4Ioctl);
    UNUSED(u4ParaInLen);
    UNUSED(u4ParaOutLen);
    UNUSED(pu4RealParaOutLen);
    if (a_u4Ioctl == ACDK_CMD_RESET_LAYER_BUFFER) {
        ACDK_LOGD("ACDK_CMD_RESET_LAYER_BUFFER");
    } else if (a_u4Ioctl == ACDK_CMD_SET_SRC_DEV) {
        MINT32*pSrcDev = reinterpret_cast<MINT32*>(puParaIn);
        switch (*pSrcDev) {
        // define by ACDK, ref to Ftm_camera.cpp,
        // 0x1: main, 0x2: sub, 0x4: main2, 0x8: sub2
        case 0x08:
            // define by Sensor, ref to IHalSensor.h
            *pSrcDev = NSCam::SENSOR_DEV_MAIN_2;
            break;
        case 0x10:
            *pSrcDev = NSCam::SENSOR_DEV_SUB_2;
            break;
        case 0x20:
            *pSrcDev = NSCam::SENSOR_DEV_MAIN_3;
            break;
        case 0x40:
            *pSrcDev = NSCam::SENSOR_DEV_MAIN_4;
            break;
        default:
            break;
        }
        err = setSrcDev(*pSrcDev);

        if (err != ACDK_RETURN_NO_ERROR) {
            ACDK_LOGE("ACDK_CMD_SET_SRC_DEV fail(0x%x)", err);
        }
    } else if (a_u4Ioctl == ACDK_CMD_GET_CHECKSUM) {
        *(reinterpret_cast<MUINT32*>(puParaOut)) = mGetCheckSumValue;
        ACDK_LOGD("ACDK_CMD_GET_CHECKSUM(%u)",
            *(reinterpret_cast<MUINT32*>(puParaOut)));
    } else if (a_u4Ioctl == ACDK_CMD_GET_SENSOR_MODE_NUM) {
        *(reinterpret_cast<MUINT32*>(puParaOut)) = mSensorModeNum;
        ACDK_LOGD("ACDK_CMD_GET_SENSOR_MODE_NUM(%u)",
            *(reinterpret_cast<MUINT32*>(puParaOut)));
    } else if (a_u4Ioctl == ACDK_CMD_PREVIEW_START) {
        PACDK_PREVIEW_STRUCT pCamPreview =
            reinterpret_cast<ACDK_PREVIEW_STRUCT *>(puParaIn);

        ACDK_LOGD("ACDK_CMD_PREVIEW_START");
        ACDK_LOGD("Preview Width:%d", pCamPreview->u4PrvW);
        ACDK_LOGD("Preview Height:%d", pCamPreview->u4PrvH);
        ACDK_LOGD("Preview HDREn:%d", pCamPreview->u16HDRModeEn);
        ACDK_LOGD("Preview OP Type:%d", pCamPreview->u4OperaType);

        mHDR_EN = pCamPreview->u16HDRModeEn;

        mTestPatternOut = pCamPreview->u16PreviewTestPatEn;

        /* 0: Pure ISP, 1: Eng ISP */
        if (pCamPreview->u4OperaType == 0) {
            mIsISPEng = 0;
            err = startPreview(pCamPreview->fpPrvCB);
        } else {  //  manual mode
            mIsISPEng = 1;
            err = startPreview(pCamPreview->fpPrvCB);
        }

        if (err != ACDK_RETURN_NO_ERROR) {
            ACDK_LOGE("ACDK_CMD_PREVIEW_START fail(0x%x)", err);
        }
    } else if (a_u4Ioctl == ACDK_CMD_PREVIEW_STOP) {
        ACDK_LOGD("ACDK_CMD_PREVIEW_STOP");
        err = stopPreview();

        if (err != ACDK_RETURN_NO_ERROR) {
            ACDK_LOGE("ACDK_CMD_PREVIEW_STOP fail(0x%x)", err);
        }
    } else if (a_u4Ioctl == ACDK_CMD_CAPTURE) {
        PACDK_CAPTURE_STRUCT pCapConfig =
            reinterpret_cast<ACDK_CAPTURE_STRUCT *>(puParaIn);
        ACDK_LOGD("ACDK_CMD_CAPTURE");
        ACDK_LOGD("Capture Mode:%d", pCapConfig->eCameraMode);
        ACDK_LOGD("Operation Mode:%d", pCapConfig->eOperaMode);
        ACDK_LOGD("Format:%d", pCapConfig->eOutputFormat);
        ACDK_LOGD("Width:%d", pCapConfig->u2JPEGEncWidth);
        ACDK_LOGD("Height:%d", pCapConfig->u2JPEGEncHeight);
        ACDK_LOGD("CB:%p", pCapConfig->fpCapCB);
        ACDK_LOGD("cap cnt:%d", pCapConfig->u4CapCount);
        ACDK_LOGD("isSave:%d", pCapConfig->i4IsSave);
        ACDK_LOGD("MFLL_En:%d", pCapConfig->MFLL_En);
        ACDK_LOGD("mHDR_En:%d", pCapConfig->HDRModeEn);
        ACDK_LOGD("eMultiNR:%d", pCapConfig->eMultiNR);

        // get operation mode
        mOperaMode = pCapConfig->eOperaMode;
        mIsSOI     = MTRUE;  // MTRUE: JFPIF header, MFALSE: EXIF  header
        mMFLL_EN   = pCapConfig->MFLL_En;
        mEMultiNR  = pCapConfig->eMultiNR;
        mHDR_EN    = pCapConfig->HDRModeEn;

        switch (pCapConfig->eOutputFormat) {
            case JPEG_TYPE :
            case PURE_RAW8_TYPE :
            case PURE_RAW10_TYPE :
            case PROCESSED_RAW8_TYPE :
            case PROCESSED_RAW10_TYPE :
                /* 0: Pure ISP, 1: Eng ISP */
                if (mIsISPEng == 0) {
                    err = GetPureRaw(pCapConfig->eCameraMode,
                                  pCapConfig->eOutputFormat,
                                  pCapConfig->fpCapCB,
                                  pCapConfig->u2JPEGEncWidth,
                                  pCapConfig->u2JPEGEncHeight,
                                  pCapConfig->u4CapCount,
                                  pCapConfig->i4IsSave);
                } else {
                    err = takePicture/*_CameraDev*/(pCapConfig->eCameraMode,
                                  pCapConfig->eOutputFormat,
                                  pCapConfig->fpCapCB,
                                  pCapConfig->u2JPEGEncWidth,
                                  pCapConfig->u2JPEGEncHeight,
                                  pCapConfig->u4CapCount,
                                  pCapConfig->i4IsSave);
                }

                break;
            default :
                ACDK_LOGE("No Support Format");
                err = ACDK_RETURN_API_FAIL;
                break;
        }

        if (err != ACDK_RETURN_NO_ERROR) {
            ACDK_LOGE("ACDK_CMD_CAPTURE fail(0x%x)", err);
        }
    }

    return err;
}

/*******************************************************************************
*Functionality : set DestWidth/Height based on mode and mSensorResolution
********************************************************************************/
inline void NSACDK::AcdkMain::setDimension(
        MUINT32 const mode, MUINT32 &mDestWidth, MUINT32 &mDestHeight) {
  if (mode == PREVIEW_MODE) {
    mDestWidth = mSensorResolution.SensorWidth[0];
    mDestHeight = mSensorResolution.SensorHeight[0];
  } else if (mode == VIDEO_MODE) {
    mDestWidth = mSensorResolution.SensorWidth[2];
    mDestHeight = mSensorResolution.SensorHeight[2];
  }  else if (mode == VIDEO1_MODE) {
    mDestWidth = mSensorResolution.SensorWidth[3];
    mDestHeight = mSensorResolution.SensorHeight[3];
  } else if (mode == VIDEO2_MODE) {
    mDestWidth = mSensorResolution.SensorWidth[4];
    mDestHeight = mSensorResolution.SensorHeight[4];
  } else if (mode == VIDEO3_MODE) {
    mDestWidth = mSensorResolution.SensorWidth[5];
    mDestHeight = mSensorResolution.SensorHeight[5];
  } else if (mode == VIDEO4_MODE) {
    mDestWidth = mSensorResolution.SensorWidth[6];
    mDestHeight = mSensorResolution.SensorHeight[6];
  } else if (mode == VIDEO5_MODE) {
    mDestWidth = mSensorResolution.SensorWidth[7];
    mDestHeight = mSensorResolution.SensorHeight[7];
  } else if (mode == VIDEO6_MODE) {
    mDestWidth = mSensorResolution.SensorWidth[8];
    mDestHeight = mSensorResolution.SensorHeight[8];
  } else if (mode == VIDEO7_MODE) {
    mDestWidth = mSensorResolution.SensorWidth[9];
    mDestHeight = mSensorResolution.SensorHeight[9];
  } else {
    mDestWidth = mSensorResolution.SensorWidth[1];
    mDestHeight = mSensorResolution.SensorHeight[1];
  }
}

/*******************************************************************************
*Functionality : set DestScenario based on mode
********************************************************************************/
inline void NSACDK::AcdkMain::setScenario(MUINT32 const mode,
                                            MUINT32 &DestScenario) {
  if (mode == PREVIEW_MODE) {
    DestScenario = SENSOR_SCENARIO_ID_NORMAL_PREVIEW;
  } else if (mode == VIDEO_MODE) {
    DestScenario = SENSOR_SCENARIO_ID_NORMAL_VIDEO;
  } else if (mode == VIDEO1_MODE) {
    DestScenario = SENSOR_SCENARIO_ID_HIGHSPEED_VIDEO;
  } else if (mode == VIDEO2_MODE) {
    DestScenario = SENSOR_SCENARIO_ID_SLIM_VIDEO;
  }  else if (mode == VIDEO3_MODE) {
    DestScenario = SENSOR_SCENARIO_ID_CUSTOM1;
  } else if (mode == VIDEO4_MODE) {
    DestScenario = SENSOR_SCENARIO_ID_CUSTOM2;
  } else if (mode == VIDEO5_MODE) {
    DestScenario = SENSOR_SCENARIO_ID_CUSTOM3;
  } else if (mode == VIDEO6_MODE) {
    DestScenario = SENSOR_SCENARIO_ID_CUSTOM4;
  } else if (mode == VIDEO7_MODE) {
    DestScenario = SENSOR_SCENARIO_ID_CUSTOM5;
  } else {
    DestScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
  }
}
