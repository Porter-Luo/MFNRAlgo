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
#ifdef ACDK_EN_COMMON_DISPLAY
#define ACDK_DISPLAY_FORMAT eImgFmt_BGRA8888
/* Display driver only support BGRA888 after isp_6s. */
#else
#define ACDK_DISPLAY_FORMAT NSCam::eImgFmt_YUY2
#endif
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
    , mPrvWidth(320)
    , mPrvHeight(240)
    , mPrvStartX(0)
    , mPrvStartY(0)
    , mOrientation(0)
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
    , mLCMOrientation(0)
    , mSurfaceIndex(0)
    , m_pSensorHalObj(NULL)
    , mSensorCallerName("ACDK")
    , mSensorInit(MFALSE)
    , mu4SensorDelay(0)
    , mSupportedSensorDev(0)
    , mSensorType(0)
    , mSensorOrientation(0)
    , mSensorVFlip(0)
    , mSensorHFlip(0)
    , mSensorIndex(0)
    , mSetShutTime(0)
    , mGetShutTime(0)
    , mGetCheckSumValue(0)
    , mGetAFInfo(0)
    , mSensorModeNum(0)
    , PureRaw_BufAddr(NULL)
    , Capture_BufAddr(NULL)
    , Capture_Size(0)
    , mStride(0) {
    ACDK_LOGD("+");
    UNUSED(mFocusDone);
    m_pAcdkSurfaceViewObj = NULL;
    if (bypassFlag & ACDK_BYPASS_SURFACEVIEW) {
        m_pAcdkSurfaceViewObj = AcdkSurfaceView::createInstance(MTRUE);
    } else {
        m_pAcdkSurfaceViewObj = AcdkSurfaceView::createInstance();
    }

    if (m_pAcdkSurfaceViewObj == NULL) {
        ACDK_LOGE("Can not create surface view obj");
    }

    // ====== AcdkMhal ======

    m_pAcdkMhalObj = NULL;
    m_pAcdkMhalObj = NSAcdkMhal::AcdkMhalBase::createInstance(0);
    if (m_pAcdkMhalObj == NULL) {
        ACDK_LOGE("Can not create AcdkMhal obj");
    }
#if 0  // use_acdk_eng
    m_pAcdkMhalObjEng = NULL;
    m_pAcdkMhalObjEng = NSAcdkMhal::AcdkMhalBase::createInstance(1);
    if (m_pAcdkMhalObjEng == NULL) {
        ACDK_LOGE("Can not create AcdkMhal obj");
    }
#endif
    m_pAcdkUtilityObj = AcdkUtility::createInstance();
    if (m_pAcdkUtilityObj == NULL) {
        ACDK_LOGE("Can not create AcdkUtility obj");
    }

    for (MINT32 i = 0; i < OVERLAY_BUFFER_CNT; ++i) {
       // Pass1 : Pure Raw buffer
       mPrvIMemInfo[i].size = mPrvIMemInfo[i].virtAddr
                = mPrvIMemInfo[i].phyAddr = 0;
       mPrvIMemInfo[i].memID = -5;
       // Pass1 : FullG buffer
       mPrvIMemInfoRRZO[i].size = mPrvIMemInfoRRZO[i].virtAddr
                = mPrvIMemInfoRRZO[i].phyAddr = 0;
       mPrvIMemInfoRRZO[i].memID = -5;
       // Pass2 output buffer
       mDispIMemInfo[i].size = mDispIMemInfo[i].virtAddr
                = mDispIMemInfo[i].phyAddr = 0;
       mDispIMemInfo[i].memID = -5;
    }

    for (MINT32 i = 0; i < SURFACE_NUM; ++i) {
        // overlay buffer
        mSurfaceIMemInfo[i].size = mSurfaceIMemInfo[i].virtAddr
                = mSurfaceIMemInfo[i].phyAddr = 0;
        mSurfaceIMemInfo[i].memID = -5;
    }

    mRawIMemInfo.size = mRawIMemInfo.virtAddr = mRawIMemInfo.phyAddr = 0;
    mRawIMemInfo.memID = -5;

    mJpgIMemInfo.size = mJpgIMemInfo.virtAddr = mJpgIMemInfo.phyAddr = 0;
    mJpgIMemInfo.memID = -5;

    mQvIMemInfo.size = mQvIMemInfo.virtAddr = mQvIMemInfo.phyAddr = 0;
    mQvIMemInfo.memID = -5;

    mCapIMemInfo.size = mCapIMemInfo.virtAddr = mCapIMemInfo.phyAddr = 0;
    mCapIMemInfo.memID = -5;

    memset(&mSensorFormatInfo, 0, sizeof(acdkSensorRawImageInfo_t));
    memset(&mSensorResolution, 0, sizeof(ACDK_SENSOR_RESOLUTION_INFO_STRUCT));
    memset(&sensorStaticInfo, 0, sizeof(NSCam::SensorStaticInfo));

    ACDK_LOGD("-");
}

/*******************************************************************************
*Destructor
********************************************************************************/
NSACDK::AcdkMain::~AcdkMain() {
    ACDK_LOGD("+");

    // g_pAcdkMainObj = NULL;

    if (m_pAcdkSurfaceViewObj != NULL) {
        m_pAcdkSurfaceViewObj->destroyInstance();
        m_pAcdkSurfaceViewObj = NULL;
    }

    if (m_pAcdkMhalObj != NULL) {
        m_pAcdkMhalObj->destroyInstance();
        delete m_pAcdkMhalObj;
        m_pAcdkMhalObj = NULL;
    }
#if 0  // use_acdk_eng
    if (m_pAcdkMhalObjEng != NULL) {
        m_pAcdkMhalObjEng->destroyInstance();
        delete m_pAcdkMhalObjEng;
        m_pAcdkMhalObjEng = NULL;
    }
#endif
    if (m_pAcdkUtilityObj != NULL) {
        m_pAcdkUtilityObj->destroyInstance();
        delete m_pAcdkUtilityObj;
        m_pAcdkUtilityObj = NULL;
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

    if (m_pAcdkSurfaceViewObj == NULL) {
        ACDK_LOGE("Null SurfaceView Obj");
        err = ACDK_RETURN_NULL_OBJ;
        goto INIT_Exit;
    }

    if (m_pAcdkMhalObj == NULL) {
        ACDK_LOGE("Null AcdkMhal Obj");
        err = ACDK_RETURN_NULL_OBJ;
        goto INIT_Exit;
    }
#if 0  // use_acdk_eng
    if (m_pAcdkMhalObjEng == NULL) {
        ACDK_LOGE("Null AcdkMhal Obj");
        err = ACDK_RETURN_NULL_OBJ;
        goto INIT_Exit;
    }
#endif
    if (m_pAcdkUtilityObj == NULL) {
        ACDK_LOGE("Null AcdkUtilityObj Obj");
        err = ACDK_RETURN_NULL_OBJ;
        goto INIT_Exit;
    }

    if (!m_pAcdkUtilityObj->init()) {
        ACDK_LOGE("m_pAcdkUtilityObj->init() error");
        err = ACDK_RETURN_NULL_OBJ;
        goto INIT_Exit;
    }

    //======  Surface View Setting ======

    err = m_pAcdkSurfaceViewObj->init();
    if (err != ACDK_RETURN_NO_ERROR) {
        ACDK_LOGE("Faile to init surfaceview err(0x%x)", err);
        goto INIT_Exit;
    }

    m_pAcdkSurfaceViewObj->getSurfaceInfo(width, height, mLCMOrientation);

    ACDK_LOGD("width(%u),height(%u),mLCMOrientation(%u)",
        width, height, mLCMOrientation);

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

    #if 0
    if (mLCMOrientation == 180) {
        mLCMOrientation = 0;
    }

    if (mSensorDev == NSCam::SENSOR_DEV_SUB) {
        mOrientation = (mLCMOrientation - mSensorOrientation + 360) % 360;
    } else {
        mOrientation = (mLCMOrientation + mSensorOrientation) % 360;
    }
    #else
    // For LCM 270or90 & subcam used(tablet)
    #ifdef MTK_SUB2_IMGSENSOR
    if (((mSensorDev == NSCam::SENSOR_DEV_SUB) ||
            (mSensorDev == NSCam::SENSOR_DEV_SUB_2)) &&
            (mLCMOrientation == 270 || mLCMOrientation == 90)) {
    #else
    if ((mSensorDev == NSCam::SENSOR_DEV_SUB) && (mLCMOrientation == 270
        || mLCMOrientation == 90)) {
    #endif
        mOrientation = (mLCMOrientation + mSensorOrientation + 180) % 360;
    } else {
        mOrientation = (mLCMOrientation + mSensorOrientation) % 360;
    }
    #endif

    calcPreviewWin(width, height, mPrvStartX, mPrvStartY,
        mPrvWidth, mPrvHeight);

    ACDK_LOGD("mOrientation(%u), mSensorOrientation(%u)",
        mOrientation, mSensorOrientation);
    ACDK_LOGD("prvStartX(%u), prvStartY(%u)", mPrvStartX, mPrvStartY);
    ACDK_LOGD("prvWidth(%u), prvHeight(%u)" , mPrvWidth, mPrvHeight);

    //====== Initialize AcdkMhal ======
    err = m_pAcdkMhalObj->acdkMhalInit();
    if (err != ACDK_RETURN_NO_ERROR) {
        ACDK_LOGE("acdkMhalInit Fail(0x%x)", err);
        goto INIT_Exit;
    }
#if 0  // use_acdk_eng
    err = m_pAcdkMhalObjEng->acdkMhalInit();
    if (err != ACDK_RETURN_NO_ERROR) {
        ACDK_LOGE("acdkMhalInit Fail(0x%x)", err);
        goto INIT_Exit;
    }
#endif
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
#if 0  // use_acdk_eng
    if (m_pAcdkMhalObjEng) {
        m_pAcdkMhalObjEng->acdkMhalUninit();
    }
#endif
    if (m_pAcdkSurfaceViewObj) {
        m_pAcdkSurfaceViewObj->uninit();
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
#if 0  // use_acdk_eng
    if (m_pAcdkMhalObjEng!= NULL) {
        err = m_pAcdkMhalObjEng->acdkMhalUninit();
        if (err != ACDK_RETURN_NO_ERROR) {
            ACDK_LOGE("Faile to uninit acdkMhalUninit(0x%x)", err);
        }
    }
#endif

    // ====== AcdkSurface =====

    if (m_pAcdkSurfaceViewObj != NULL) {
        err = m_pAcdkSurfaceViewObj->uninit();
        if (err != ACDK_RETURN_NO_ERROR) {
            ACDK_LOGE("Faile to uninit surfaceview(0x%x)", err);
        }
    }

    if (m_pSensorHalObj != NULL) {
        m_pSensorHalObj->powerOff(mSensorCallerName, 1, &msensorArray[0]);
        m_pSensorHalObj->destroyInstance(mSensorCallerName);
        m_pSensorHalObj = NULL;
    }

    if (mSurfaceIMemInfo[0].virtAddr != 0) {
        destroyMemBuf(SURFACE_NUM, mSurfaceIMemInfo);
    }

    if (m_pAcdkUtilityObj != NULL) {
        if (!m_pAcdkUtilityObj->uninit()) {
            ACDK_LOGE("Faile to uninit");
        }
        m_pAcdkUtilityObj->destroyInstance();
        m_pAcdkUtilityObj = NULL;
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

    // get sensro delay frame count
    mu4SensorDelay = 0;  // sensorStaticInfo[0].previewDelayFrame;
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
    ACDK_LOGD("Delay frame(0x%x)", mu4SensorDelay);

getSensorInfoExit:

    ACDK_LOGD("-");

    return err;
}


/*******************************************************************************
*
********************************************************************************/
MINT32 NSACDK::AcdkMain::calcPreviewWin(
                   MUINT32 const surfaceWidth,
                   MUINT32 const surfaceHeight,
                   MUINT32 &x,
                   MUINT32 &y,
                   MUINT32 &width,
                   MUINT32 &height) {
    ACDK_LOGD("+");

    //====== Local Variable ======

    MUINT32 offset = 0;
    MUINT32 tempW = surfaceWidth, tempH = surfaceHeight;
    MUINT32 degree = mOrientation;

    //====== Calculation ======

    // decide preview size && offset
    // the screen scan direction has a angle's shift to camera sensor
    UNUSED(offset);
    if (degree == 90 || degree== 270) {  // Sensor need to rotate
        tempW = surfaceHeight;
        tempH = surfaceWidth;
    }

    if (tempW > tempH) {
        width  = (tempH / 3 * 4);
        height = (width / 4 * 3);
    } else {
        height = (tempW / 4 * 3);
        width  = (height / 3 * 4);
    }

    m_pAcdkUtilityObj->queryPrvSize(width, height);

    x = (tempW - width)  / 2;
    y = (tempH - height) / 2;

    if (degree == 90 || degree== 270) {  // Sensor need to rotate
        SWAP(x, y);
        SWAP(width, height);
    }

    ACDK_LOGD("-");
    return ACDK_RETURN_NO_ERROR;
}

/*******************************************************************************
*
********************************************************************************/
MINT32 NSACDK::AcdkMain::createMemBuf(MUINT32 &memSize,
        MUINT32 bufCnt, AMEM_BUF_INFO *bufInfo) {
    ACDK_LOGD("bufCnt(%d)", bufCnt);

    MINT32 err = ACDK_RETURN_NO_ERROR;
    MUINT32 alingSize = (memSize + L1_CACHE_BYTES - 1) & ~(L1_CACHE_BYTES - 1);

    ACDK_LOGD("memSize(%u),alingSize(%u)", memSize, alingSize);

    memSize = alingSize;

    if (bufCnt > 1) {  // more than one
        for (MUINT32 i = 0; i < bufCnt; ++i) {
            bufInfo[i].size = alingSize;

            if (m_pAcdkUtilityObj->allocVirtBuf(&bufInfo[i]) < 0) {
                ACDK_LOGE("allocVirtBuf() error, i(%d)", i);
                err = ACDK_RETURN_API_FAIL;
            }

            if (m_pAcdkUtilityObj->mapPhyAddr(&bufInfo[i]) < 0) {
                ACDK_LOGE("mapPhyAddr() error, i(%d)", i);
                err = ACDK_RETURN_API_FAIL;
            }
        }
    } else {
        bufInfo->size = alingSize;

        if (m_pAcdkUtilityObj->allocVirtBuf(bufInfo) < 0) {
            ACDK_LOGE("allocVirtBuf() error");
            err = ACDK_RETURN_API_FAIL;
        }

        if (m_pAcdkUtilityObj->mapPhyAddr(bufInfo) < 0) {
            ACDK_LOGE("mapPhyAddr() error");
            err = ACDK_RETURN_API_FAIL;
        }
    }

    ACDK_LOGD("-");
    return err;
}


/******************************************************************************
*
*******************************************************************************/
MINT32 NSACDK::AcdkMain::destroyMemBuf(MUINT32 bufCnt, AMEM_BUF_INFO *bufInfo) {
    ACDK_LOGD("bufCnt(%d)", bufCnt);

    MINT32 err = ACDK_RETURN_NO_ERROR;

    if (bufCnt > 1) {  // more than one
        for (MUINT32 i = 0; i < bufCnt; ++i) {
            if (0 == bufInfo[i].virtAddr) {
                ACDK_LOGD("Buffer doesn't exist, i(%d)", i);
                continue;
            }

            if (m_pAcdkUtilityObj->unmapPhyAddr(&bufInfo[i]) < 0) {
                ACDK_LOGE("unmapPhyAddr() error, i(%d)", i);
                err = ACDK_RETURN_API_FAIL;
            }

            if (m_pAcdkUtilityObj->freeVirtBuf(&bufInfo[i]) < 0) {
                ACDK_LOGE("freeVirtBuf() error, i(%d)", i);
                err = ACDK_RETURN_API_FAIL;
            }
        }
    } else {
        if (0 == bufInfo->virtAddr) {
            ACDK_LOGD("Buffer doesn't exist");
        }

        if (m_pAcdkUtilityObj->unmapPhyAddr(bufInfo) < 0) {
            ACDK_LOGE("unmapPhyAddr() error");
            err = ACDK_RETURN_API_FAIL;
        }

        if (m_pAcdkUtilityObj->freeVirtBuf(bufInfo) < 0) {
            ACDK_LOGE("freeVirtBuf() error");
            err = ACDK_RETURN_API_FAIL;
        }
    }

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

    //====== Format Setting ======
    if (mSensorType == NSCam::SENSOR_TYPE_RAW) {  // RAW
        if (FormatType == 0) {
            // get RAW image bit depth
            tempFormat = _MAP_BDPTH_TO_IMGFMT(mSensorFormatInfo.u4BitDepth);

            if (widthAlign != tempWidth) {
                ACDK_LOGE("Width not aligned: %d_%d", tempWidth, widthAlign);
            }

#if 0
            getNormalPipeModule()->query(PORT_IMGO.index,
                                        ENPipeQueryCmd_STRIDE_BYTE,
                                        tempFormat,
                                        tempWidth,
                                        qry);
            tempSize = qry.stride_byte * tempHeight;
#endif

            if (ACDK_RETURN_NO_ERROR != m_pAcdkUtilityObj->queryImageStride(
                                                                tempFormat,
                                                                tempWidth,
                                                                0,
                                                                &stride_BYTE)) {
                ACDK_LOGE("RAW - queryImageStride fail(0) : %d", stride_BYTE);
                return ACDK_RETURN_API_FAIL;
            }

            tempSize = stride_BYTE * tempHeight;

            // set value
            imgSize   = tempSize;
            imgFormat = tempFormat;

            ACDK_LOGD("RAW : imgSize(%d) imgFormat(0x%x) stride_byte(%d)",
                imgSize, imgFormat, stride_BYTE);

            if (imgStride != NULL) {
                imgStride[0] = widthAlign;
                imgStride[1] = 0;
                imgStride[2] = 0;
                ACDK_LOGD("RAW : imgStride[0](%u)", imgStride[0]);
            }

        } else {
            // get RAW image bit depth
            switch (mSensorFormatInfo.u4BitDepth) {
                case NSCam::RAW_SENSOR_8BIT :
                    tempFormat = NSCam::eImgFmt_FG_BAYER8;
                    break;
                case NSCam::RAW_SENSOR_10BIT :
                    tempFormat = NSCam::eImgFmt_FG_BAYER10;
                    break;
                case NSCam::RAW_SENSOR_12BIT :
                    tempFormat = NSCam::eImgFmt_FG_BAYER12;
                    break;
                case NSCam::RAW_SENSOR_14BIT :
                    tempFormat = NSCam::eImgFmt_FG_BAYER14;
                    break;
                default : tempFormat = NSCam::eImgFmt_UNKNOWN;
                          ACDK_LOGE("unknown raw image bit depth(%u)",
                                        mSensorFormatInfo.u4BitDepth);
                          return ACDK_RETURN_INVALID_PARA;
            }


            // calculate real stride and get byte per pixel.for RAW sensor only
            if (ACDK_RETURN_NO_ERROR !=
                        m_pAcdkUtilityObj->queryRAWImgFullGInfo(tempFormat,
                                                tempWidth,
                                                widthAlign,
                                                tempRAWPixelByte)) {
                ACDK_LOGE("queryRAWImgFullGInfo fail");
                return ACDK_RETURN_API_FAIL;
            } else {
                tempSize = (widthAlign * tempHeight*15)>>3;
            }

            imgSize   = tempSize;
            imgFormat = tempFormat;
            ACDK_LOGD("RAW : imgSize(%u),imgFormat(0x%x)", imgSize, imgFormat);

            if (imgStride != NULL) {
                imgStride[0] = widthAlign;
                imgStride[1] = 0;
                imgStride[2] = 0;
                ACDK_LOGD("RAW : imgStride[0](%u)", imgStride[0]);
            }
        }
    } else if (mSensorType == NSCam::SENSOR_TYPE_YUV) {
        // mapping YUV format between Sensor_Hal and CamIOPipe
        // Cb = U, Cr = V

        switch (mSensorFormatInfo.u4Order) {
            case NSCam::SENSOR_FORMAT_ORDER_UYVY :
                tempFormat = NSCam::eImgFmt_UYVY;
                break;
            case NSCam::SENSOR_FORMAT_ORDER_VYUY :
                tempFormat = NSCam::eImgFmt_VYUY;
                break;
            case NSCam::SENSOR_FORMAT_ORDER_YUYV :
                tempFormat = NSCam::eImgFmt_YUY2;
                break;
            case NSCam::SENSOR_FORMAT_ORDER_YVYU :
                tempFormat = NSCam::eImgFmt_YVYU;
                break;
            default : tempFormat = NSCam::eImgFmt_UNKNOWN;
                      ACDK_LOGE("unknown YUV type(0x%x)",
                                    mSensorFormatInfo.u4Order);
                      return ACDK_RETURN_INVALID_PARA;
        }

        // calculate image size
        if (ACDK_RETURN_NO_ERROR != m_pAcdkUtilityObj->queryImageSize(
                                                            tempFormat,
                                                            tempWidth,
                                                            tempHeight,
                                                            tempSize)) {
            ACDK_LOGE("YUV - queryImageSize fail");
            return ACDK_RETURN_API_FAIL;
        }

        // calculate image stride

        if (imgStride != NULL) {
            if (ACDK_RETURN_NO_ERROR != m_pAcdkUtilityObj->queryImageStride(
                                tempFormat, tempWidth, 0, &imgStride[0])) {
                ACDK_LOGE("YUV - queryImageStride fail(0) : %d", imgStride[0]);
                return ACDK_RETURN_API_FAIL;
            }

            if (ACDK_RETURN_NO_ERROR != m_pAcdkUtilityObj->queryImageStride(
                                tempFormat, tempWidth, 1, &imgStride[1])) {
                ACDK_LOGE("YUV - queryImageStride fail(1) : %d", imgStride[1]);
                return ACDK_RETURN_API_FAIL;
            }

            if (ACDK_RETURN_NO_ERROR != m_pAcdkUtilityObj->queryImageStride(
                                tempFormat, tempWidth, 2, &imgStride[2])) {
                ACDK_LOGE("YUV - queryImageStride fail(2) : %d", imgStride[2]);
                return ACDK_RETURN_API_FAIL;
            }

            ACDK_LOGD(
                "YUV - imgStride[0](%u),imgStride[1](%u),imgStride[2](%u)",
                                imgStride[0], imgStride[1], imgStride[2]);
        }
        // set value
        imgSize = tempSize;
        imgFormat = tempFormat;
        ACDK_LOGD("YUV - imgSize(%u),imgFormat(0x%x)", imgSize, imgFormat);

    } else {
        ACDK_LOGD("sensor type not yet");
    }

    return ACDK_RETURN_NO_ERROR;
}

/*******************************************************************************
*
********************************************************************************/
MINT32 NSACDK::AcdkMain::startPreview(Func_CB prvCb) {
    ACDK_LOGD("+");

    UNUSED(prvCb);
    MINT32 err = ACDK_RETURN_NO_ERROR;
    MUINT32 sensorImgSize = 0;
    MUINT32 RRZOImgSize = 0;
    MUINT32 RRZOWidth = 0;
    MUINT32 FormatType = 0;  // 0:BAYER, 1:FULL-G
    MUINT32 displaySize = 0, sensorFormatRaw = 0;
    // OVL support YUY2/RGB565
    // MUINT32 dispalyFormat = eImgFmt_RGB565;
    MUINT32 dispalyFormat = ACDK_DISPLAY_FORMAT;
    MUINT32 sensorStride[3] = {0}, RRZOStride[3] = {0}, dispalyStride[3] = {0};
    MUINT32 sensor_mode = CAPTURE_MODE;
    NSCam::IHalSensor::ConfigParam configParam[1];


    int32_t status = 0;  // (int32_t)NSCam::camsys::pipemgr::EPipeMgr::NO_ERROR;
    NSCam::camsys::pipemgr::isp7::IPipeMgr::PipelineDeployStatus buildStatus;
    NSCam::camsys::pipemgr::isp7::SensorInfo sensorInfo;
    std::vector<NSCam::camsys::pipemgr::isp7::StreamInfo> streamInfos;
    NSCam::camsys::pipemgr::isp7::StreamInfo imgoInfo;
    NSCam::camsys::pipemgr::isp7::EngineType engineType;

    std::shared_ptr<NSCam::camsys::pipemgr::isp7::IPipeMgr> pipeMgr;
    std::shared_ptr<NSCam::camsys::pipemgr::isp7::ICamsysDeployment>
        camsysDeploy;
    std::shared_ptr<NSCam::camsys::pipemgr::isp7::ICamsysDeployment>
                                                            resultCamsysDeploy;
    std::shared_ptr<NSCam::camsys::pipemgr::isp7::IPipelineDeployment>
        pipelineDeploy;
    std::shared_ptr<NSCam::camsys::pipemgr::isp7::ICamsysDeploymentBuilder>
        camsysDeployBuilder =
        NSCam::camsys::pipemgr::isp7::
            IPipeMgr::getInstance()->getDeploymentBuilder();

    std::shared_ptr<NSCam::camsys::pipemgr::isp7::IPipelineDeployment> pipe;
    uint32_t imgo_buffer_size;
    std::vector<NSCam::camsys::pipemgr::isp7::StreamInfo> resultInfos;

    // NormalPipe_QueryInfo    rrzoQry;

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

    if (!m_pSensorHalObj) {
        ACDK_LOGE("IHalSensor createSensor fail");
        err = ACDK_RETURN_API_FAIL;
        goto startPreviewExit;
    }

    // Open sensor number decide by sensorArray
    m_pSensorHalObj->powerOn(mSensorCallerName, 1, &msensorArray[0]);

    // get sensor test pattern checksum value
    err = m_pSensorHalObj->sendCommand(mSensorDev,
                        NSCam::SENSOR_CMD_GET_TEST_PATTERN_CHECKSUM_VALUE,
                        (MINTPTR)&mGetCheckSumValue, 0, 0);
    ACDK_LOGD("Checksum value(0x%x)", mGetCheckSumValue);
    if (err != ACDK_RETURN_NO_ERROR) {
        ACDK_LOGE("SENSOR_CMD_GET_TEST_PATTERN_CHECKSUM_VALUE fail(0x%x)", err);
        err = ACDK_RETURN_API_FAIL;
        goto startPreviewExit;
    }

    #ifdef CAM_FULLSIZE_PREVIEW
    sensor_mode = CAPTURE_MODE;
    #elif defined CAM_VIDEO_MODE_TEST
    sensor_mode = VIDEO_MODE;
    #else
    sensor_mode = PREVIEW_MODE;
    #endif

    // ====== Calculate Memory Size ======
    // calculate pass1 frame buffer size and stride
    err = sensorFormatSetting(sensor_mode, FormatType, sensorFormatRaw,
                                sensorImgSize, &sensorStride[0]);
    if (err != ACDK_RETURN_NO_ERROR) {
        ACDK_LOGE("sensorFormatSetting fail(0x%x)", err);
        err = ACDK_RETURN_API_FAIL;
        goto startPreviewExit;
    }

    MUINT32 tempWidth, tempHeight;
    MUINT32 tempFormat;
    MUINT32 stride_BYTE;

    setDimension(sensor_mode, tempWidth, tempHeight);
    tempFormat = _MAP_BDPTH_TO_IMGFMT(mSensorFormatInfo.u4BitDepth);
    if (ACDK_RETURN_NO_ERROR != m_pAcdkUtilityObj->queryImageStride(
                tempFormat, tempWidth, 0, &stride_BYTE)) {
        ACDK_LOGE("RAW - queryImageStride fail(0) : %d", stride_BYTE);
        return ACDK_RETURN_API_FAIL;
    }

#ifdef ACDK_IPBASE_ISP30_SUPPORT
#ifdef CAM_FULLSIZE_PREVIEW
    RRZOWidth       = mSensorResolution.SensorWidth[1]/2;
    RRZOStride[0]   = mSensorResolution.SensorWidth[1]/2;
#else
    RRZOWidth       = mSensorResolution.SensorWidth[0]/2;
    RRZOStride[0]   = mSensorResolution.SensorWidth[0]/2;
#endif

    RRZOImgSize     = (stride_BYTE * 2);
#else
    RRZOWidth       = mSensorResolution.SensorWidth[1]/2;
    RRZOStride[0]   = mSensorResolution.SensorWidth[1]/2;
    RRZOImgSize     = (stride_BYTE * mSensorResolution.SensorWidth[1]/2);
#endif

    ACDK_LOGD("RRZOImgSize(%d) rrzo_stride_byte(%d)", RRZOImgSize, stride_BYTE);

    // calculate display frame buffer size and stride
    if (ACDK_RETURN_NO_ERROR != m_pAcdkUtilityObj->queryImageSize(
                dispalyFormat, mPrvWidth, mPrvHeight, displaySize)) {
        ACDK_LOGE("RAW - queryImageSize fail : %d", stride_BYTE);
        return ACDK_RETURN_API_FAIL;
    }
    if (ACDK_RETURN_NO_ERROR != m_pAcdkUtilityObj->queryImageStride(
                dispalyFormat, mPrvWidth, 0, &dispalyStride[0])) {
        ACDK_LOGE("RAW - queryImageStride fail(0) : %d", stride_BYTE);
        return ACDK_RETURN_API_FAIL;
    }
    if (ACDK_RETURN_NO_ERROR != m_pAcdkUtilityObj->queryImageStride(
                dispalyFormat, mPrvWidth, 1, &dispalyStride[1])) {
        ACDK_LOGE("RAW - queryImageStride fail(1) : %d", stride_BYTE);
        return ACDK_RETURN_API_FAIL;
    }
    if (ACDK_RETURN_NO_ERROR != m_pAcdkUtilityObj->queryImageStride(
                dispalyFormat, mPrvWidth, 2, &dispalyStride[2])) {
        ACDK_LOGE("RAW - queryImageStride fail(2) : %d", stride_BYTE);
        return ACDK_RETURN_API_FAIL;
    }

    ACDK_LOGD("sensorImgSize(%u), displaySize(%u)", sensorImgSize, displaySize);

    pipeMgr = NSCam::camsys::pipemgr::isp7::IPipeMgr::getInstance();

    if (mSensorDev == NSCam::SENSOR_DEV_MAIN) {
        sensorInfo.id = NSCam::camsys::pipemgr::isp7::MAIN_CAM;
    } else if (mSensorDev == NSCam::SENSOR_DEV_SUB) {
        sensorInfo.id = NSCam::camsys::pipemgr::isp7::SUB_CAM;
    } else if (mSensorDev == NSCam::SENSOR_DEV_MAIN_2) {
        sensorInfo.id = NSCam::camsys::pipemgr::isp7::MAIN2_CAM;
    } else if (mSensorDev == NSCam::SENSOR_DEV_MAIN_3) {
        sensorInfo.id = NSCam::camsys::pipemgr::isp7::MAIN3_CAM;
    } else {
        sensorInfo.id = NSCam::camsys::pipemgr::isp7::MAIN_CAM;
    }
    sensorInfo.size.w = mSensorResolution.SensorWidth[1];
    sensorInfo.size.h = mSensorResolution.SensorHeight[1];
    sensorInfo.sensorMode = NSCam::camsys::pipemgr::isp7::NORMAL;
    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
    sensorInfo.fps = sensorStaticInfo[0]
        .mode_stats[SENSOR_SCENARIO_ID_NORMAL_CAPTURE].fps/10;

    imgoInfo.nodeId = NSCam::camsys::pipemgr::isp7::NODE_ID_SV_MAIN_STREAM;
    imgoInfo.size.w = mSensorResolution.SensorWidth[1];
    imgoInfo.size.h = mSensorResolution.SensorHeight[1];
    imgoInfo.imageFormat = sensorFormatRaw;
    imgoInfo.rawFormat = NSCam::camsys::pipemgr::isp7::PURE_RAW;
    imgoInfo.pool.bufNum = OVERLAY_BUFFER_CNT;
    streamInfos.push_back(imgoInfo);
    engineType = NSCam::camsys::pipemgr::isp7::CAMSV;

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    pipelineDeploy = camsysDeploy->getPipeline(sensorInfo.id,
                                 NSCam::camsys::pipemgr::isp7::CHANNEL_ID_IMG0);

    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);
    pipelineDeploy->setChannelId(NSCam::camsys::pipemgr::isp7::CHANNEL_ID_IMG0);

    resultCamsysDeploy =
            camsysDeployBuilder->createCamsysDeployment();
    buildStatus = pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)NSCam::camsys::pipemgr::isp7::EPipeMgr::NO_ERROR) {
        ACDK_LOGE("camsys deployment build error %d", status);
    }

    // check IMGO sizeimage and allocate dma buffer
    pipe = resultCamsysDeploy->getPipeline(sensorInfo.id,
                                 NSCam::camsys::pipemgr::isp7::CHANNEL_ID_IMG0);
    resultInfos = pipe->getStreamInfo();
    for (NSCam::camsys::pipemgr::isp7::StreamInfo &info : resultInfos) {
        switch (info.nodeId) {
            case NSCam::camsys::pipemgr::isp7::NODE_ID_SV_MAIN_STREAM:
                // allocate imgo buffer
                imgo_buffer_size = info.sizeImage;
                mStride = info.stride;
                ACDK_LOGD("imgo_buffer_size: %u", imgo_buffer_size);
                ACDK_LOGD("info.stride: %u", mStride);
                break;
            default:
                break;
        }
    }

    // pass1-IMGO Out
    createMemBuf(imgo_buffer_size, OVERLAY_BUFFER_CNT, mPrvIMemInfo);
    // pass1-RRZO Out
    createMemBuf(RRZOImgSize, OVERLAY_BUFFER_CNT, mPrvIMemInfoRRZO);
    // pass2-video out
    createMemBuf(displaySize, OVERLAY_BUFFER_CNT, mDispIMemInfo);
    // Raw buffer
    createMemBuf(sensorImgSize, 1, &mCapIMemInfo);
    if (mSurfaceIMemInfo[0].virtAddr == 0) {
        // surface-frame buffer
        createMemBuf(displaySize, SURFACE_NUM, mSurfaceIMemInfo);
    }

    ACDK_LOGD("mPrvIMemInfo     : size(sensorImgSize) = %u",
        mPrvIMemInfo[0].size);
    ACDK_LOGD("mPrvIMemInfoRRZO : size(RRZOImgSize) = %u",
        mPrvIMemInfoRRZO[0].size);
    ACDK_LOGD("mDispIMemInfo    : size(displaySize) = %u",
        mDispIMemInfo[0].size);
    ACDK_LOGD("mSurfaceIMemInfo : size(displaySize) = %u",
        mSurfaceIMemInfo[0].size);

    for (MINT32 i = 0; i < OVERLAY_BUFFER_CNT; ++i) {
        ACDK_LOGD("prvVA[%d]  = %p, prvPA[%d]  = %p",
            i, reinterpret_cast<MUINT8*>(mPrvIMemInfo[i].virtAddr),
            i, reinterpret_cast<MUINT8*>(mPrvIMemInfo[i].phyAddr));
        ACDK_LOGD("rrzoVA[%d] = %p, rrzoPA[%d]  = %p",
            i, reinterpret_cast<MUINT8*>(mPrvIMemInfoRRZO[i].virtAddr),
            i, reinterpret_cast<MUINT8*>(mPrvIMemInfoRRZO[i].phyAddr));
        ACDK_LOGD("dispVA[%d] = %p, dispPA[%d] = %p",
            i, reinterpret_cast<MUINT8*>(mDispIMemInfo[i].virtAddr),
            i, reinterpret_cast<MUINT8*>(mDispIMemInfo[i].phyAddr));
    }

    for (MINT32 i = 0; i < SURFACE_NUM; ++i) {
        ACDK_LOGD("surfaceVA[%d] = %p, surfacePA[%d] = %p",
            i, reinterpret_cast<MUINT8*>(mSurfaceIMemInfo[i].virtAddr),
            i, reinterpret_cast<MUINT8*>(mSurfaceIMemInfo[i].phyAddr));
    }

    // init value
    for (MINT32 i = 0; i < OVERLAY_BUFFER_CNT; ++i) {
        if (0 == mPrvIMemInfo[i].virtAddr && 0 == mPrvIMemInfo[i].phyAddr) {
            ACDK_LOGE("mPrvIMemInfo[%d] Get the memory fail", i);
            err = ACDK_RETURN_MEMORY_ERROR;
            goto startPreviewExit;
        } else {
            memset(reinterpret_cast<MUINT8*>(mPrvIMemInfo[i].virtAddr), 0,
                        mPrvIMemInfo[i].size);
            memset(reinterpret_cast<MUINT8*>(mPrvIMemInfoRRZO[i].virtAddr),
                        0, mPrvIMemInfoRRZO[i].size);
        }

        if (0 == mDispIMemInfo[i].virtAddr && 0 == mDispIMemInfo[i].phyAddr) {
            ACDK_LOGE("mDispIMemInfo[%d] Get the memory fail", i);
            err = ACDK_RETURN_MEMORY_ERROR;
            goto startPreviewExit;
        } else {
            memset(reinterpret_cast<MUINT8*>(mDispIMemInfo[i].virtAddr),
                        0, mDispIMemInfo[i].size);
        }
    }

    for (MINT32 i = 0; i < SURFACE_NUM; ++i) {
        if (0 == mSurfaceIMemInfo[i].virtAddr
                        && 0 == mSurfaceIMemInfo[i].phyAddr) {
            ACDK_LOGE("mSurfaceIMemInfo[%d] Get the memory fail", i);
            err = ACDK_RETURN_MEMORY_ERROR;
            goto startPreviewExit;
        } else {
            // for OVL output using rgb565 = 0x0000->black color
            // for OVL output using yuv422 = 0x0000->Green color,
            // 0x0080->Black color
            // only first frame reset
            if (mFrameCnt == 0) {
                memset(reinterpret_cast<MUINT8*>(mSurfaceIMemInfo[i].virtAddr),
                        0, mSurfaceIMemInfo[i].size);
            }
         }
    }

    // ====== Config Sensor ======
    ACDK_LOGD("Sensor FPS: %d, %d, %d",
        sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_NORMAL_CAPTURE].fps,
        sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_NORMAL_PREVIEW].fps,
        sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_NORMAL_VIDEO].fps);

    // Open sensor number decide by sensorArray
    // m_pSensorHalObj->powerOn(mSensorCallerName, 1, &msensorArray[0]);
    #ifdef CAM_FULLSIZE_PREVIEW
    configParam[0] = {
        .index              = mSensorIndex,  // modify
        .crop               = NSCam::MSize(
            sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_NORMAL_CAPTURE]
                .cropInfo.w2_tg_size,
            sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_NORMAL_CAPTURE]
                .cropInfo.h2_tg_size),
        .scenarioId         = SENSOR_SCENARIO_ID_NORMAL_CAPTURE,
        .isBypassScenario   = 0,
        .isContinuous       = 1,
        .HDRMode            = 0,
        .framerate          = sensorStaticInfo[0]
            .mode_stats[SENSOR_SCENARIO_ID_NORMAL_CAPTURE].fps/10,
        .twopixelOn         = 0,
        .debugMode          = 0,
    };
    #elif defined CAM_VIDEO_MODE_TEST
    configParam[0] = {
        .index              = mSensorIndex,
        .crop               = NSCam::MSize(
            sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_NORMAL_VIDEO]
                .cropInfo.w2_tg_size,
            sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_NORMAL_VIDEO]
                .cropInfo.h2_tg_size),
        .scenarioId         = SENSOR_SCENARIO_ID_NORMAL_VIDEO,
        .isBypassScenario   = 0,
        .isContinuous       = 1,
        .HDRMode            = 0,
        .framerate          = sensorStaticInfo[0]
            .mode_stats[SENSOR_SCENARIO_ID_NORMAL_VIDEO].fps/10,
        .twopixelOn         = 0,
        .debugMode          = 0,
    };
    #else
    configParam[0] = {
        .index              = mSensorIndex,  // modify
        .crop               = NSCam::MSize(
            sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_NORMAL_PREVIEW]
                .cropInfo.w2_tg_size,
            sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_NORMAL_PREVIEW]
                .cropInfo.h2_tg_size),
        .scenarioId         = SENSOR_SCENARIO_ID_NORMAL_PREVIEW,
        .isBypassScenario   = 0,
        .isContinuous       = 1,
        .HDRMode            = 0,
        .framerate          =
            sensorStaticInfo[0].mode_stats[SENSOR_SCENARIO_ID_NORMAL_PREVIEW]
                .fps/10,
        .twopixelOn         = 0,
        .debugMode          = 0,
    };
    #endif

#ifdef MTK_SUB2_IMGSENSOR
    if (mSensorDev == NSCam::SENSOR_DEV_MAIN) {
        // main sensor & atv use sensorHalaram[0]
        ACDK_LOGD("main/atv-Continous=%u", configParam[0].isContinuous);
        ACDK_LOGD("main/atv-BypassSensorScenario=%u",
                configParam[0].isBypassScenario);
    } else if (mSensorDev == NSCam::SENSOR_DEV_SUB
            || mSensorDev == NSCam::SENSOR_DEV_MAIN_2
            || mSensorDev == NSCam::SENSOR_DEV_MAIN_
            || mSensorDev == NSCam::SENSOR_DEV_SUB_2) {
            // main2 & sub & sub2 sensor
        ACDK_LOGD("main2/sub-Continous=%u", configParam[0].isContinuous);
        ACDK_LOGD("main2/sub-BypassSensorScenario=%u",
                        configParam[0].isBypassScenario);
    }
#else
    if (mSensorDev == NSCam::SENSOR_DEV_MAIN) {
        // main sensor & atv use sensorHalaram[0]
        ACDK_LOGD("main/atv-Continous=%u", configParam[0].isContinuous);
        ACDK_LOGD("main/atv-BypassSensorScenario=%u",
                configParam[0].isBypassScenario);
    } else if ((mSensorDev == NSCam::SENSOR_DEV_SUB)
            || (mSensorDev == NSCam::SENSOR_DEV_MAIN_2)
            || (mSensorDev == NSCam::SENSOR_DEV_MAIN_3)
            || (mSensorDev == NSCam::SENSOR_DEV_MAIN_4)) {
            // main2 & sub sensor
        ACDK_LOGD("main2/sub-Continous=%u", configParam[0].isContinuous);
        ACDK_LOGD("main2/sub-BypassSensorScenario=%u",
                        configParam[0].isBypassScenario);
    }
#endif

    // ====== Preview Parameter Setting ======
    memset(&mAcdkMhalPrvParam, 0, sizeof(NSAcdkMhal::acdkMhalPrvParam_t));

    // preview param setting
    // mAcdkMhalPrvParam.scenarioHW         = eScenarioID_VSS;
    mAcdkMhalPrvParam.sensorID          = mSensorDev;  // Main/ sub/ Main2
    mAcdkMhalPrvParam.sensorIndex       = mSensorIndex;  // Sensor Index
    mAcdkMhalPrvParam.sensorConfigParam[0] = configParam[0];
    // mAcdkMhalPrvParam.mSensorPixelMode  = sensorDynamicInfo[0].pixelMode;
    mAcdkMhalPrvParam.sensorFullWidth   = mSensorResolution.SensorWidth[1];
    mAcdkMhalPrvParam.sensorFullHeight  = mSensorResolution.SensorHeight[1];
    #ifdef CAM_FULLSIZE_PREVIEW
    mAcdkMhalPrvParam.sensorWidth       = mSensorResolution.SensorWidth[1];
    mAcdkMhalPrvParam.sensorHeight      = mSensorResolution.SensorHeight[1];
    #else
    mAcdkMhalPrvParam.sensorWidth       = mSensorResolution.SensorWidth[0];
    mAcdkMhalPrvParam.sensorHeight     = mSensorResolution.SensorHeight[0];
    #endif
    mAcdkMhalPrvParam.rrzoWidth         = RRZOWidth;
    mAcdkMhalPrvParam.sensorStride[0]   = sensorStride[0];
    mAcdkMhalPrvParam.sensorStride[1]   = sensorStride[1];
    mAcdkMhalPrvParam.sensorStride[2]   = sensorStride[2];
    mAcdkMhalPrvParam.rrzoStride[0]     = RRZOStride[0];
    mAcdkMhalPrvParam.rrzoStride[1]     = RRZOStride[1];
    mAcdkMhalPrvParam.rrzoStride[2]     = RRZOStride[2];
    mAcdkMhalPrvParam.sensorType        = mSensorType;
    mAcdkMhalPrvParam.sensorFormat      = sensorFormatRaw;
    mAcdkMhalPrvParam.sensorColorOrder  = mSensorFormatInfo.u4Order;
    mAcdkMhalPrvParam.mu4SensorDelay    = mu4SensorDelay;
    mAcdkMhalPrvParam.imgImemBuf        = mPrvIMemInfo;
    mAcdkMhalPrvParam.rrzoImemBuf       = mPrvIMemInfoRRZO;
    mAcdkMhalPrvParam.dispImemBuf       = mDispIMemInfo;
    mAcdkMhalPrvParam.frmParam.w        = mPrvWidth;
    mAcdkMhalPrvParam.frmParam.h        = mPrvHeight;
    mAcdkMhalPrvParam.frmParam.flip     = mSensorHFlip ? MTRUE : MFALSE;
    mAcdkMhalPrvParam.frmParam.stride[0] = dispalyStride[0];
    mAcdkMhalPrvParam.frmParam.stride[1] = dispalyStride[1];
    mAcdkMhalPrvParam.frmParam.stride[2] = dispalyStride[2];
    mAcdkMhalPrvParam.frmParam.frmFormat = dispalyFormat;
    mAcdkMhalPrvParam.acdkMainObserver  = acdkObserver(cameraCallback, this);
    mAcdkMhalPrvParam.testPatternEn     = mTestPatternOut;
    mAcdkMhalPrvParam.pHalSensorObj     = m_pSensorHalObj;
    mAcdkMhalPrvParam.sensorInfo        = sensorInfo;
    mAcdkMhalPrvParam.streamInfos       = resultInfos;
    mAcdkMhalPrvParam.stride            = mStride;

    switch (mOrientation) { /* TBD fixme */
        case 0 : mAcdkMhalPrvParam.frmParam.orientation = 0;
            break;
        case 90 : mAcdkMhalPrvParam.frmParam.orientation =
                                    NSCam::eTransform_ROT_90;
            break;
        case 180 : mAcdkMhalPrvParam.frmParam.orientation =
                                    NSCam::eTransform_ROT_180;
            break;
        case 270 : mAcdkMhalPrvParam.frmParam.orientation =
                                    NSCam::eTransform_ROT_270;
            break;
    }

    ACDK_LOGD("scenarioHW      = %d", (MINT32)mAcdkMhalPrvParam.scenarioHW);
    ACDK_LOGD("sensorID        = %d", (MINT32)mAcdkMhalPrvParam.sensorID);
    // ACDK_LOGD("mSensorPixelMode= %d",
    //         (MINT32)mAcdkMhalPrvParam.mSensorPixelMode);
    ACDK_LOGD("sensorWidth     = %u", mAcdkMhalPrvParam.sensorWidth);
    ACDK_LOGD("sensorHeight    = %u", mAcdkMhalPrvParam.sensorHeight);
    ACDK_LOGD("rrzoWidth       = %u", mAcdkMhalPrvParam.rrzoWidth);
    ACDK_LOGD("sensorStride[0] = %u", mAcdkMhalPrvParam.sensorStride[0]);
    ACDK_LOGD("sensorStride[1] = %u", mAcdkMhalPrvParam.sensorStride[1]);
    ACDK_LOGD("sensorStride[2] = %u", mAcdkMhalPrvParam.sensorStride[2]);
    ACDK_LOGD("rrzoStride[0]   = %u", mAcdkMhalPrvParam.rrzoStride[0]);
    ACDK_LOGD("rrzoStride[1]   = %u", mAcdkMhalPrvParam.rrzoStride[1]);
    ACDK_LOGD("rrzoStride[2]   = %u", mAcdkMhalPrvParam.rrzoStride[2]);
    ACDK_LOGD("sensorType      = %u", mAcdkMhalPrvParam.sensorType);
    ACDK_LOGD("sensorFormat    = 0x%x", mAcdkMhalPrvParam.sensorFormat);
    ACDK_LOGD("colorOrder      = %u", mAcdkMhalPrvParam.sensorColorOrder);
    ACDK_LOGD("frmParam.w      = %u", mAcdkMhalPrvParam.frmParam.w);
    ACDK_LOGD("frmParam.h      = %u", mAcdkMhalPrvParam.frmParam.h);
    ACDK_LOGD("frmParam.orientation = %d",
            mAcdkMhalPrvParam.frmParam.orientation);
    ACDK_LOGD("frmParam.flip   = %d", mAcdkMhalPrvParam.frmParam.flip);
    ACDK_LOGD("frmParam.stride[0] = %u", mAcdkMhalPrvParam.frmParam.stride[0]);
    ACDK_LOGD("frmParam.stride[1] = %u", mAcdkMhalPrvParam.frmParam.stride[1]);
    ACDK_LOGD("frmParam.stride[2] = %u", mAcdkMhalPrvParam.frmParam.stride[2]);
    ACDK_LOGD("frmParam.frmFormat = 0x%x",
            mAcdkMhalPrvParam.frmParam.frmFormat);


    ACDK_LOGD("mAcdkMhalPrvParam.imgImemBuf.size= 0x%x",
            mAcdkMhalPrvParam.imgImemBuf->size);
    ACDK_LOGD("mAcdkMhalPrvParam.imgImemBuf.memID= %d",
            mAcdkMhalPrvParam.imgImemBuf->memID);
    ACDK_LOGD("mAcdkMhalPrvParam.imgImemBuf.ionfd= %d",
            mAcdkMhalPrvParam.imgImemBuf->ionfd);
    ACDK_LOGD("mAcdkMhalPrvParam.imgImemBuf.virtAddr= 0x%lx",
            mAcdkMhalPrvParam.imgImemBuf->virtAddr);
    ACDK_LOGD("mAcdkMhalPrvParam.imgImemBuf.phyAddr= 0x%lx",
            mAcdkMhalPrvParam.imgImemBuf->phyAddr);
    ACDK_LOGD("mAcdkMhalPrvParam.imgImemBuf.size= %d",
            mAcdkMhalPrvParam.imgImemBuf->size);

    // ====== AcdkMhal PreviewStart ======

    if (mIsISPEng == 0) {
        err = m_pAcdkMhalObj->acdkMhalPreviewStart(&mAcdkMhalPrvParam);
    }

#if 0  // use_acdk_eng
    if (mIsISPEng == 0) {
        err = m_pAcdkMhalObj->acdkMhalPreviewStart(&mAcdkMhalPrvParam);
    } else {
        err = m_pAcdkMhalObjEng->acdkMhalPreviewStart(&mAcdkMhalPrvParam);
    }
#endif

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
    ACDK_LOGD("+");

    MINT32 err = ACDK_RETURN_NO_ERROR;
    std::shared_ptr<NSCam::camsys::pipemgr::isp7::IPipeMgr> pipeMgr;

    // ====== AcdkMhal PreviewStop ======

    if (mIsISPEng == 0) {
        err = m_pAcdkMhalObj->acdkMhalPreviewStop();
    }

#if 0  // use_acdk_eng
    if (mIsISPEng == 0) {
        err = m_pAcdkMhalObj->acdkMhalPreviewStop();
    } else {
        err = m_pAcdkMhalObjEng->acdkMhalPreviewStop();
    }
#endif

    pipeMgr = NSCam::camsys::pipemgr::isp7::IPipeMgr::getInstance();
    pipeMgr->cleanInstance();

    if (err != ACDK_RETURN_NO_ERROR) {
        ACDK_LOGE("stopPreview Fail(err=0x%x)", err);
        err = ACDK_RETURN_API_FAIL;
    }

    // ====== Free Memory ======
    if (mPrvIMemInfo[0].virtAddr != 0) {
        destroyMemBuf(OVERLAY_BUFFER_CNT, mPrvIMemInfo);
    }
    if (mPrvIMemInfoRRZO[0].virtAddr != 0) {
        destroyMemBuf(OVERLAY_BUFFER_CNT, mPrvIMemInfoRRZO);
    }

    if (mDispIMemInfo[0].virtAddr != 0) {
        destroyMemBuf(OVERLAY_BUFFER_CNT, mDispIMemInfo);
    }

    for (int i = 0; i < OVERLAY_BUFFER_CNT; ++i) {
       mPrvIMemInfo[i].size = mPrvIMemInfo[i].virtAddr
                            = mPrvIMemInfo[i].phyAddr
                            = 0;
       mPrvIMemInfo[i].memID = -5;

       mPrvIMemInfoRRZO[i].size = mPrvIMemInfoRRZO[i].virtAddr
                                = mPrvIMemInfoRRZO[i].phyAddr
                                = 0;
       mPrvIMemInfoRRZO[i].memID = -5;

       mDispIMemInfo[i].size = mDispIMemInfo[i].virtAddr
                             = mDispIMemInfo[i].phyAddr
                             = 0;
       mDispIMemInfo[i].memID = -5;
    }

    // ====== Set State ======

    acdkMainSetState(ACDK_MAIN_IDLE);

    ACDK_LOGD("-");
    return err;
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
                // acdkCapInfo.imgBufInfo.imgSize   = mRawIMemInfo.size;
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

                qret = m_pAcdkUtilityObj->queryRAWImgFormatInfo(
                                            tempFmt,
                                            acdkCapInfo.RAWImgBufInfo.imgWidth,
                                            widthAlign,
                                            tempRAWPixelByte);
                if (qret != ACDK_RETURN_NO_ERROR) {
                    ACDK_LOGE("queryRAWImgFormatInfo fail");
                }

#if 0
                getNormalPipeModule()->query(PORT_IMGO.index,
                                          ENPipeQueryCmd_STRIDE_BYTE,
                                          tempFmt,
                                          acdkCapInfo.RAWImgBufInfo.imgWidth,
                                          qry);
#endif
                if (ACDK_RETURN_NO_ERROR !=
                                m_pAcdkUtilityObj->queryImageStride(
                                            tempFmt,
                                            acdkCapInfo.RAWImgBufInfo.imgWidth,
                                            0,
                                            &stride_BYTE)) {
                    ACDK_LOGE("RAW - queryImageStride fail(0) : %d",
                                  stride_BYTE);
                    return ACDK_RETURN_API_FAIL;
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

                ACDK_LOGD("Save image file name:%s, w(%d), h(%d)",
                            szFileName, mPrvWidth, mPrvHeight);
                if (fclose(pFp)) {
                    ACDK_LOGE("[Error] %s: fclose failed\n", __func__);
                }
            }
        }
        capCb(&acdkCapInfo);
    }

    // ====== Uninit and Release ======
    // free memory
    if (mRawIMemInfo.virtAddr != 0) {
        destroyMemBuf(1, &mRawIMemInfo);
        mRawIMemInfo.size = mRawIMemInfo.virtAddr = mRawIMemInfo.phyAddr = 0;
        mRawIMemInfo.memID = -5;
    }

    if (mJpgIMemInfo.virtAddr != 0) {
        destroyMemBuf(1, &mJpgIMemInfo);
        mJpgIMemInfo.size = mJpgIMemInfo.virtAddr = mJpgIMemInfo.phyAddr = 0;
        mJpgIMemInfo.memID = -5;
    }

    if (mQvIMemInfo.virtAddr != 0) {
        destroyMemBuf(1, &mQvIMemInfo);
        mQvIMemInfo.size = mQvIMemInfo.virtAddr = mQvIMemInfo.phyAddr = 0;
        mQvIMemInfo.memID = -5;
    }

    if (mCapIMemInfo.virtAddr != 0) {
        destroyMemBuf(1, &mCapIMemInfo);
        mCapIMemInfo.size = mCapIMemInfo.virtAddr = mCapIMemInfo.phyAddr = 0;
        mCapIMemInfo.memID = -5;
    }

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

#if 0
#ifndef ACDK_DUMMY_ENG
MBOOL mapJpgFmt(MINT32 imgfmt, MUINT32* jpgfmt, MUINT32* planenum) {
    switch (imgfmt) {
    case NSCam::eImgFmt_YUY2:
        *planenum = 1;
        *jpgfmt = JpgEncHal::kENC_YUY2_Format;
        break;
    case eImgFmt_NV12:
        *planenum = 2;
        *jpgfmt = JpgEncHal::kENC_NV12_Format;
        break;
    case eImgFmt_NV21:
        *planenum = 2;
        *jpgfmt = JpgEncHal::kENC_NV21_Format;
        break;
    default:
        return MFALSE;
    }
    return MTRUE;
}
#endif
#endif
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
MINT32 NSACDK::AcdkMain::quickViewImg(MUINT32 qvFormat) {
    MINT32          err = ACDK_RETURN_NO_ERROR;
    MUINT8*         pQVBufIn = reinterpret_cast<MUINT8*>(mQvIMemInfo.virtAddr);
    MINT32          dumpEnable;
    AMEM_BUF_INFO   procQvMemInfo;

    if (mQvIMemInfo.virtAddr == 0) {
        ACDK_LOGE("mQvIMemInfo is empty");
        return ACDK_RETURN_NULL_OBJ;
    }

    dumpEnable = NSCam::Utils::Properties::property_get_int32(
                                "vendor.camera.acdkdump.enable", 0);

    if (dumpEnable == 5) {
        MINT32 i4WriteCnt = 0;
        char szFileName[256];
        if (snprintf(szFileName, sizeof(szFileName),
                    "%s/acdkQV1.yuv", MEDIA_PATH) < 0) {
            ACDK_LOGE("[Error] %s: snprintf failed\n", __func__);
        }

        FILE *pFp = fopen(szFileName, "wb");

        if (NULL == pFp) {
            ACDK_LOGE("Can't open file to save image");
        } else {
            i4WriteCnt = fwrite(pQVBufIn, 1, mQvIMemInfo.size, pFp);
            if (i4WriteCnt <= 0) {
                ACDK_LOGE("[Error] %s: fwrite failed\n", __func__);
            }

            if (fflush(pFp)) {
                ACDK_LOGE("[Error] %s: fflush failed\n", __func__);
            }

            if (0 != fsync(fileno(pFp))) {
                ACDK_LOGE("fync fail");
            }

            ACDK_LOGD("Save image file name:%s, w(%d), h(%d)",
                        szFileName, mQVWidth, mQVHeight);

            if (fclose(pFp)) {
                ACDK_LOGE("[Error] %s: fclose failed\n", __func__);
            }
        }
    }

    createMemBuf(mQvIMemInfo.size, 1, &procQvMemInfo);

    ACDK_LOGD("procQvMemInfo : vir(%p),phy(%p)",
                reinterpret_cast<MUINT8*>(procQvMemInfo.virtAddr),
                reinterpret_cast<MUINT8*>(procQvMemInfo.phyAddr));
#ifdef ACDK_EN_COMMON_DISPLAY
// mmap use copy only; else surfaceview overlay use imageProcess
    memcpy(reinterpret_cast<MUINT8*>(procQvMemInfo.virtAddr),
                reinterpret_cast<MUINT8*>(mQvIMemInfo.virtAddr),
                procQvMemInfo.size);
#else

    /* pass2 handled image rotate, except flip */
    m_pAcdkUtilityObj->imageProcess(qvFormat,
                                    qvFormat,
                                    mQVWidth,
                                    mQVHeight,
                                    0,
                                    mSensorHFlip,
                                    mQvIMemInfo,
                                    procQvMemInfo);
#endif
    if (dumpEnable == 5) {
        MINT32 i4WriteCnt = 0;
        char szFileName[256];
        if (snprintf(szFileName, sizeof(szFileName),
                "%s/acdkQV2.rgb", MEDIA_PATH) < 0) {
            ACDK_LOGE("[Error] %s: snprintf failed\n", __func__);
        }

        FILE *pFp = fopen(szFileName, "wb");

        if (NULL == pFp) {
            ACDK_LOGE("Can't open file to save image");
        } else {
            i4WriteCnt = fwrite(
                reinterpret_cast<MUINT8*>(procQvMemInfo.virtAddr),
                1,
                procQvMemInfo.size,
                pFp);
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
                szFileName, mQVWidth, mQVHeight);
        }
    }

    ACDK_LOGD("surface [%d] QV_VA(%p) => VA_PA(%p_%p)",
            mSurfaceIndex,
            reinterpret_cast<MUINT8*>(procQvMemInfo.virtAddr),
            reinterpret_cast<MUINT8*>(mSurfaceIMemInfo[mSurfaceIndex].virtAddr),
            reinterpret_cast<MUINT8*>(mSurfaceIMemInfo[mSurfaceIndex].phyAddr));

    // show frame by overlay
    if ((90 == mOrientation) || (270 == mOrientation)) {
        err = m_pAcdkSurfaceViewObj->setOverlayInfo(0,
                                mPrvStartX,
                                mPrvStartY,
                                mQVHeight,
                                mQVWidth,
                                mSurfaceIMemInfo[mSurfaceIndex].phyAddr,
                                mSurfaceIMemInfo[mSurfaceIndex].virtAddr,
                                mOrientation);
    } else {
        err = m_pAcdkSurfaceViewObj->setOverlayInfo(0,
                                mPrvStartX,
                                mPrvStartY,
                                mQVWidth,
                                mQVHeight,
                                mSurfaceIMemInfo[mSurfaceIndex].phyAddr,
                                mSurfaceIMemInfo[mSurfaceIndex].virtAddr,
                                mOrientation);
    }

    if (err != ACDK_RETURN_NO_ERROR) {
        ACDK_LOGE("setOverlayInfo fail err(0x%x)", err);
        err = ACDK_RETURN_API_FAIL;
        goto quickViewImgExit;
    }

    ACDK_LOGD("qv size %d, %d", procQvMemInfo.size, mQvIMemInfo.size);

#ifdef ACDK_EN_COMMON_DISPLAY
    memcpy(reinterpret_cast<void*>(mSurfaceIMemInfo[mSurfaceIndex].virtAddr),
            reinterpret_cast<void*>(mQvIMemInfo.virtAddr),
            mQvIMemInfo.size);  // no mirror@sub
#else
    memcpy(reinterpret_cast<void*>(mSurfaceIMemInfo[mSurfaceIndex].virtAddr),
            reinterpret_cast<void*>(procQvMemInfo.virtAddr),
            procQvMemInfo.size);  // mirror@sub
#endif
    m_pAcdkUtilityObj->cacheSyncbyRange(AMEM_CACHECTRL_ENUM_FLUSH,
                                &mSurfaceIMemInfo[mSurfaceIndex]);

    err = m_pAcdkSurfaceViewObj->refresh();
    if (err != ACDK_RETURN_NO_ERROR) {
        ACDK_LOGE("refresh fail err(0x%x)", err);
        err = ACDK_RETURN_API_FAIL;
        goto quickViewImgExit;
    }
#ifdef ACDK_EN_COMMON_DISPLAY
    usleep(5000000); /* user experience */
#endif
    mSurfaceIndex = (mSurfaceIndex + 1) % SURFACE_NUM;

quickViewImgExit:

    if (procQvMemInfo.virtAddr != 0) {
        destroyMemBuf(1, &procQvMemInfo);
    }

    ACDK_LOGD("-");

    return err;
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

/*******************************************************************************
*
********************************************************************************/
MINT32 NSACDK::AcdkMain::setOperMode(eACDK_OPERA_MODE eOperMode) {
    ACDK_LOGD("eOperMode(%d)", eOperMode);
    mOperaMode = eOperMode;
    return ACDK_RETURN_NO_ERROR;
}

/*******************************************************************************
*
********************************************************************************/
MINT32 NSACDK::AcdkMain::setShutterTime(MUINT32 a_Time) {
    ACDK_LOGD("time(%u)", a_Time);

    mSetShutTime = a_Time;

    return ACDK_RETURN_NO_ERROR;
}
/*******************************************************************************
*
********************************************************************************/

MBOOL NSACDK::AcdkMain::makeExifHeader(MUINT32 const u4CamMode,
                                    MUINT8* const puThumbBuf,
                                    MUINT32 const u4ThumbSize,
                                    MUINT8* puExifBuf,
                                    MUINT32 &u4FinalExifSize,
                                    MUINT32 u4ImgIndex,
                                    MUINT32 u4GroupId) {
    ACDK_LOGD(
        "+ (u4CamMode, puThumbBuf, u4ThumbSize, puExifBuf) = (%d, %p, %d, %p)",
                           u4CamMode,  puThumbBuf, u4ThumbSize, puExifBuf);

    if (u4ThumbSize > 63 * 1024) {
        ACDK_LOGD(
        "The thumbnail size is large than 63K, the exif header will be broken");
    }
    bool ret = true;
    UNUSED(u4FinalExifSize);
    UNUSED(u4ImgIndex);
    UNUSED(u4GroupId);
#if 0
    uint32_t u4App1HeaderSize = 0;
    uint32_t u4AppnHeaderSize = 0;

    uint32_t exifHeaderSize = 0;
    CamExif rCamExif;
    CamExifParam rExifParam;
    CamDbgParam rDbgParam;
    MUINT32 capFormat = NSCam::eImgFmt_YUY2;

    // shot param
    ShotParam rShotParam((EImageFormat)capFormat,  // yuv format
        mCapWidth,               // picutre width
        mCapHeight,              // picture height
        0,                       // picture rotation (mOrientation)
        0,                       // picture flip => single shot not support
        NSCam::eImgFmt_YUY2,            // postview format
        mQVWidth,                // postview width
        mQVHeight,               // postview height
        0,  // postview rotation => no use.
            //  acdkMain should handle rotation by itself
        0,  // postview flip => single shot not support
        100);  // u4ZoomRatio

    // the bitstream already rotated. rotation should be 0
    rExifParam.u4Orientation = 0;
    rExifParam.u4ZoomRatio = 100;

    // camera_info rCameraInfo
    //      = MtkCamUtils::DevMetaInfo::queryCameraInfo(getOpenId());
    rExifParam.u4Facing = mSensorDev;  // Main/Sub Camera

    rExifParam.u4ImgIndex = u4ImgIndex;
    rExifParam.u4GroupId = u4GroupId;

    rExifParam.u4FocusH = 0;
    rExifParam.u4FocusL = 0;

    //! CamDbgParam (for camMode, shotMode)
    rDbgParam.u4CamMode = u4CamMode;
    rDbgParam.u4ShotMode = 0;  // getShotMode();

    rCamExif.init(rExifParam,  rDbgParam);

    Hal3AIf* p3AHal = Hal3AIf::createInstance((halSensorDev_e)mSensorDev);
    SensorHal* pSensorHal = SensorHal::createInstance();

    p3AHal->set3AEXIFInfo(&rCamExif);
    // the bitstream already rotated. it need to swap the width/height
    if (90 == rShotParam.u4PictureRotation
                             || 270 == rShotParam.u4PictureRotation) {
        rCamExif.makeExifApp1(rShotParam.u4PictureHeight,
                             rShotParam.u4PictureWidth,
                             u4ThumbSize, puExifBuf,
                             &u4App1HeaderSize);
    } else {
        rCamExif.makeExifApp1(rShotParam.u4PictureWidth,
                             rShotParam.u4PictureHeight,
                             u4ThumbSize, puExifBuf,
                             &u4App1HeaderSize);
    }
    // copy thumbnail image after APP1
    MUINT8* pdest = puExifBuf + u4App1HeaderSize;
    ::memcpy(pdest, puThumbBuf, u4ThumbSize);

    // 3A Debug Info
    p3AHal->setDebugInfo(&rCamExif);

    // Sensor Debug Info
    pSensorHal->setDebugInfo(&rCamExif);
    pdest = puExifBuf + u4App1HeaderSize + u4ThumbSize;

    rCamExif.appendDebugExif(pdest, &u4AppnHeaderSize);
    rCamExif.uninit();

    u4FinalExifSize = u4App1HeaderSize + u4ThumbSize + u4AppnHeaderSize;
    p3AHal->destroyInstance();
    pSensorHal->destroyInstance();

    ACDK_LOGD("- (app1Size, appnSize, exifSize) = (%d, %d, %d)",
            u4App1HeaderSize, u4AppnHeaderSize, u4FinalExifSize);
#endif
    return ret;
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
    acdkCbParam.addr1    = pCBInfo->mAddr1;
    acdkCbParam.addr2    = pCBInfo->mAddr2;
    acdkCbParam.imgSize  = pCBInfo->mDataSize1;
    acdkCbParam.thubSize = pCBInfo->mDataSize2;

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
        case ACDK_CB_RAW :  // 0x2
            ACDK_LOGD_DYN(g_acdkMainDebug, "Raw Callback");
            err = handleRAWCB(pcbParam);
            break;
        case ACDK_CB_JPEG :  // 0x3
            ACDK_LOGD_DYN(g_acdkMainDebug, "JPEG Callback");
            err =  handleJPEGCB(pcbParam);
            break;
        case ACDK_CB_QV :  // 0x4
            ACDK_LOGD_DYN(g_acdkMainDebug, "QV Callback");
            err = handleQVCB(pcbParam);
            break;
        case ACDK_CB_CAPTURE :  // 0x6
            ACDK_LOGD_DYN(g_acdkMainDebug, "Capture Callback");
            err = handleCapCB(pcbParam);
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
    MUINT8* pVirBufin  = NULL;

    ACDK_LOGD_DYN(g_acdkMainDebug, "+");

    mFrameCnt++;

    pVirBufin = pCBParam->addr1;

    PureRaw_BufAddr = pCBParam->addr2;

    ACDK_LOGD_DYN(g_acdkMainDebug, "mPrvStartX(%u),mPrvStartY(%u)",
                mPrvStartX, mPrvStartY);
    ACDK_LOGD_DYN(g_acdkMainDebug, "mPrvWidth(%u),mPrvHeight(%u)",
                mPrvWidth, mPrvHeight);
    ACDK_LOGD("sfv: index(%u),VA(%p),PA(%p),Size(%d)",
            mSurfaceIndex,
            reinterpret_cast<MUINT8*>(mSurfaceIMemInfo[mSurfaceIndex].virtAddr),
            reinterpret_cast<MUINT8*>(mSurfaceIMemInfo[mSurfaceIndex].phyAddr),
            mSurfaceIMemInfo[mSurfaceIndex].size);
    ACDK_LOGD_DYN(g_acdkMainDebug, "mOrientation(%u)", mOrientation);
    ACDK_LOGD_DYN(g_acdkMainDebug,
                    "addr1(%p)addr2(%p)imgsize(0x%x)thumbsize(0x%x)",
                    pCBParam->addr1, pCBParam->addr2,
                    pCBParam->imgSize, pCBParam->thubSize);

    if (mOrientation == 90 || mOrientation == 270) {
        err = m_pAcdkSurfaceViewObj->setOverlayInfo(0,
                                    mPrvStartX,
                                    mPrvStartY,
                                    mPrvHeight,
                                    mPrvWidth,
                                    mSurfaceIMemInfo[mSurfaceIndex].phyAddr,
                                    mSurfaceIMemInfo[mSurfaceIndex].virtAddr,
                                    mOrientation);
    } else {
        err = m_pAcdkSurfaceViewObj->setOverlayInfo(0,
                                    mPrvStartX,
                                    mPrvStartY,
                                    mPrvWidth,
                                    mPrvHeight,
                                    mSurfaceIMemInfo[mSurfaceIndex].phyAddr,
                                    mSurfaceIMemInfo[mSurfaceIndex].virtAddr,
                                    mOrientation);
    }
    if (err != ACDK_RETURN_NO_ERROR) {
        ACDK_LOGE("setOverlayInfo fail err(0x%x)", err);
        return ACDK_RETURN_API_FAIL;
    }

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

    // ====== Copy Image to Surface Memory =======
    #ifdef ACDK_EN_COMMON_DISPLAY
    // mmap use copy only; else surfaceview overlay use imageProcess
    memcpy(reinterpret_cast<MUINT8*>(mSurfaceIMemInfo[mSurfaceIndex].virtAddr),
            pVirBufin,
            mSurfaceIMemInfo[mSurfaceIndex].size);
    #else
    if ((0 == mIsISPEng) /*|| (0 == mSensorHFlip)*/) {
        memcpy(
            reinterpret_cast<MUINT8*>(mSurfaceIMemInfo[mSurfaceIndex].virtAddr),
            pVirBufin,
            mSurfaceIMemInfo[mSurfaceIndex].size);
    } else {
        AMEM_BUF_INFO ISrcMemInfo;
        MUINT32 displaySize = mSurfaceIMemInfo[mSurfaceIndex].size;
        // mPrvWidth*mPrvHeight*3/2;
        MUINT32 tempW, tempH;

        memcpy(reinterpret_cast<MUINT8*>(mDispIMemInfo[2].virtAddr),
                pVirBufin, displaySize);

        ISrcMemInfo.memID    = mDispIMemInfo[2].memID;
        ISrcMemInfo.virtAddr = mDispIMemInfo[2].virtAddr;
        ISrcMemInfo.phyAddr  = mDispIMemInfo[2].phyAddr;
        ISrcMemInfo.size     = displaySize;

        if (mOrientation == 90 || mOrientation == 270) {
            tempW = mPrvHeight;
            tempH = mPrvWidth;
        } else {
            tempW = mPrvWidth;
            tempH = mPrvHeight;
        }

        /* pass2 handled image rotate, except flip */
        m_pAcdkUtilityObj->imageProcess(mAcdkMhalPrvParam.frmParam.frmFormat,
                                        mAcdkMhalPrvParam.frmParam.frmFormat,
                                        mPrvWidth,
                                        mPrvHeight,
                                        0,
                                        mSensorHFlip,  // for sub cam
                                        ISrcMemInfo,
                                        mSurfaceIMemInfo[mSurfaceIndex]);

        ACDK_LOGD("Dst VA(%p), Src VA(%p) size(%d)",
            reinterpret_cast<MUINT8*>(mSurfaceIMemInfo[mSurfaceIndex].virtAddr),
            pVirBufin, displaySize);
    }
    #endif

    m_pAcdkUtilityObj->cacheSyncbyRange(AMEM_CACHECTRL_ENUM_FLUSH,
            &mSurfaceIMemInfo[mSurfaceIndex]);

    err = m_pAcdkSurfaceViewObj->refresh();
    if (err != ACDK_RETURN_NO_ERROR) {
        ACDK_LOGE("refresh fail err(0x%x)", err);
    }

    // update surface index
    mSurfaceIndex = (mSurfaceIndex + 1) % SURFACE_NUM;

    ACDK_LOGD_DYN(g_acdkMainDebug, "-");

    return ACDK_RETURN_NO_ERROR;
}

/*******************************************************************************
*
********************************************************************************/

MINT32 NSACDK::AcdkMain::handleRAWCB(MVOID *param) {
    acdkCallbackParam_t *pCBParam =
        reinterpret_cast<acdkCallbackParam_t *>(param);
    MUINT8* pCapBufIn;

    if (param == NULL) {
        ACDK_LOGE("param is NULL");
        return ACDK_RETURN_NULL_OBJ;
    }

    pCapBufIn = pCBParam->addr1;

    ACDK_LOGD("+ RAW src VA(%p)", pCapBufIn);

    // ====== Copy RAW Data ======
    if (mRawIMemInfo.virtAddr == 0) {
        createMemBuf(pCBParam->imgSize, 1, &mRawIMemInfo);
    }

    if (mRawIMemInfo.virtAddr == 0) {
        ACDK_LOGE("mRawIMemInfo is NULL");
        return ACDK_RETURN_NULL_OBJ;
    } else {
        memcpy(reinterpret_cast<MUINT8*>(mRawIMemInfo.virtAddr), pCapBufIn
                , mRawIMemInfo.size);
        m_pAcdkUtilityObj->cacheSyncbyRange(AMEM_CACHECTRL_ENUM_FLUSH,
                    &mRawIMemInfo);
        ACDK_LOGD("mRawIMemInfo : vir(%p),phy(%p),memID(%d)",
                    reinterpret_cast<MUINT8*>(mRawIMemInfo.virtAddr),
                    reinterpret_cast<MUINT8*>(mRawIMemInfo.phyAddr),
                    mRawIMemInfo.memID);
    }

    ACDK_LOGD("-");

    return ACDK_RETURN_NO_ERROR;
}

/*******************************************************************************
*
********************************************************************************/
MINT32 NSACDK::AcdkMain::handleJPEGCB(MVOID *param) {
    acdkCallbackParam_t *pCBParam =
        reinterpret_cast<acdkCallbackParam_t *>(param);
    MUINT8* pJpgBufIn;
    MUINT32 imgSize;

    if (param == NULL) {
        ACDK_LOGE("param is NULL");
        return ACDK_RETURN_NULL_OBJ;
    }

    pJpgBufIn = pCBParam->addr1;

    ACDK_LOGD("+ JPEG src VA(%p)", pJpgBufIn);

    if (mIsSOI)  // JFIF
        imgSize = pCBParam->imgSize;
    else  // EXIF
        imgSize = pCBParam->imgSize + 64*1024;

    // ====== Copy RAW Data ======

    if (mJpgIMemInfo.virtAddr == 0) {
        createMemBuf(imgSize, 1, &mJpgIMemInfo);
    }

    if (mJpgIMemInfo.virtAddr == 0) {
        ACDK_LOGE("mJpgIMemInfo is NULL");
        return ACDK_RETURN_NULL_OBJ;
    } else {
        if (mIsSOI) {
            memcpy(reinterpret_cast<MUINT8*>(mJpgIMemInfo.virtAddr),
                    pJpgBufIn, mJpgIMemInfo.size);

            m_pAcdkUtilityObj->cacheSyncbyRange(AMEM_CACHECTRL_ENUM_FLUSH,
                    &mJpgIMemInfo);
        } else {
            MUINT8*puExifHeaderBuf = new MUINT8[128 * 1024];
            MUINT32 u4ExifHeaderSize = 0;

            makeExifHeader(NSCam::eAppMode_FactoryMode, NULL, 0,
                    puExifHeaderBuf, u4ExifHeaderSize, 0, 0);

            ACDK_LOGD("(exifHeaderBuf, size) = (%p, %d)",
                    puExifHeaderBuf, u4ExifHeaderSize);

            memcpy(reinterpret_cast<MUINT8*>(mJpgIMemInfo.virtAddr),
                        puExifHeaderBuf, u4ExifHeaderSize);
            memcpy(reinterpret_cast<MUINT8*>(mJpgIMemInfo.virtAddr
                        + u4ExifHeaderSize),
                    pJpgBufIn, pCBParam->imgSize);

            m_pAcdkUtilityObj->cacheSyncbyRange(AMEM_CACHECTRL_ENUM_FLUSH,
                                        &mJpgIMemInfo);
            mJpgIMemInfo.size = u4ExifHeaderSize + pCBParam->imgSize;

            delete [] puExifHeaderBuf;
        }
        ACDK_LOGD("mJpgIMemInfo : vir(%p),phy(%p),memID(%d)",
                reinterpret_cast<MUINT8*>(mJpgIMemInfo.virtAddr),
                reinterpret_cast<MUINT8*>(mJpgIMemInfo.phyAddr),
                mJpgIMemInfo.memID);
    }

    ACDK_LOGD("-");

    return ACDK_RETURN_NO_ERROR;
}


/*******************************************************************************
*
********************************************************************************/
MINT32 NSACDK::AcdkMain::handleQVCB(MVOID *param) {
    acdkCallbackParam_t *pCBParam =
        reinterpret_cast<acdkCallbackParam_t *>(param);
    MUINT8* pQVBufIn;

    if (param == NULL) {
        ACDK_LOGE("param is NULL");
        return ACDK_RETURN_NULL_OBJ;
    }

    pQVBufIn = pCBParam->addr1;

    ACDK_LOGD("+ QV src VA(%p)", pQVBufIn);

    if (mQvIMemInfo.virtAddr == 0) {
        createMemBuf(pCBParam->imgSize, 1, &mQvIMemInfo);
    }

    if (mQvIMemInfo.virtAddr == 0) {
        ACDK_LOGE("mQvIMemInfo is NULL");
        return ACDK_RETURN_NULL_OBJ;
    } else {
        memcpy(reinterpret_cast<MUINT8*>(mQvIMemInfo.virtAddr),
                pQVBufIn, mQvIMemInfo.size);

        m_pAcdkUtilityObj->cacheSyncbyRange(AMEM_CACHECTRL_ENUM_FLUSH,
                &mQvIMemInfo);

        ACDK_LOGD("mQvIMemInfo : vir(%p),phy(%p),memID(%d)",
                    reinterpret_cast<MUINT8*>(mQvIMemInfo.virtAddr),
                    reinterpret_cast<MUINT8*>(mQvIMemInfo.phyAddr),
                    mQvIMemInfo.memID);
    }

    ACDK_LOGD("-");

    return ACDK_RETURN_NO_ERROR;
}
/*******************************************************************************
*
********************************************************************************/
MINT32 NSACDK::AcdkMain::handleCapCB(MVOID *param) {
    acdkCallbackParam_t *pCBParam =
        reinterpret_cast<acdkCallbackParam_t *>(param);

    MINT32 err = ACDK_RETURN_NO_ERROR;

    MUINT8* captureAddr = pCBParam->addr1;
    MUINT32 captureSize = pCBParam->imgSize;

    MINT32 i4WriteCnt = 0;
    char szFileName[256];

    ACDK_LOGD_DYN(g_acdkMainDebug, "+");

    ACDK_LOGD("CAP src VA:%p", captureAddr);

    // Copy jpeg to output buffer
    memcpy(reinterpret_cast<MUINT8*>(mCapIMemInfo.virtAddr),
            captureAddr, captureSize);
    Capture_BufAddr = reinterpret_cast<MUINT8*>(mCapIMemInfo.virtAddr);
    Capture_Size = captureSize;

    if (snprintf(szFileName, sizeof(szFileName), "%s/acdkCap.jpg",
                MEDIA_PATH) < 0) {
        ACDK_LOGE("[Error] %s: snprintf failed\n", __func__);
    }

    FILE *pFp = fopen(szFileName, "wb");

    if (NULL == pFp) {
        ACDK_LOGE("Can't open file to save image");
        err = ACDK_RETURN_NULL_OBJ;
    } else {
        i4WriteCnt = fwrite(reinterpret_cast<void*>(captureAddr),
                                1, captureSize, pFp);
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
            err = ACDK_RETURN_API_FAIL;
            goto CapCBsaveJPEGImgExit;
        }

        if (fclose(pFp)) {
            ACDK_LOGE("[Error] %s: fclose failed\n", __func__);
        }

        ACDK_LOGD("Save image file name:%s,w(%u),h(%u)",
                    szFileName, mCapWidth, mCapHeight);
    }

    ACDK_LOGD_DYN(g_acdkMainDebug, "captureAddr(%p), captureSize(%d)",
                                    captureAddr, captureSize);

    ACDK_LOGD_DYN(g_acdkMainDebug, "-");

CapCBsaveJPEGImgExit:

    return err;
}

/*******************************************************************************
*
********************************************************************************/
MINT32 NSACDK::AcdkMain::saveJPEGImg(MUINTPTR CompressBufVA,
                                                        MUINT32 CompressSize) {
    MINT32      err = ACDK_RETURN_NO_ERROR;
    MUINT8*     pImgBufIn = reinterpret_cast<MUINT8*>(CompressBufVA);
    MINT32      i4WriteCnt = 0;
    FILE*       pFp = NULL;
    char        szFileName[256];

    if (CompressBufVA == 0) {
        ACDK_LOGE("mJpgIMemInfo is empty");
        return ACDK_RETURN_NULL_OBJ;
    }

    ACDK_LOGD("+ JPEG src VA(%p)", pImgBufIn);

    if (snprintf(szFileName, sizeof(szFileName),
                "%s/acdkCap.jpg", MEDIA_PATH) <= 0) {
        ACDK_LOGE("[Error] %s: snprintf failed\n", __func__);
    }

    pFp = fopen(szFileName, "wb");

    if (NULL == pFp) {
        ACDK_LOGE("Can't open file to save image");
    } else {
        i4WriteCnt = fwrite(pImgBufIn, 1, CompressSize, pFp);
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
    }

    ACDK_LOGD("- Save image file name:%s,w(%u),h(%u)",
                szFileName, mCapWidth, mCapHeight);

    return err;
}

/*******************************************************************************
*
********************************************************************************/
MINT32 NSACDK::AcdkMain::saveRAWImg(MINT32 mode) {
    ACDK_LOGD("+");

    // ====== Check Input Argument ======

    if (mRawIMemInfo.virtAddr == 0) {
        ACDK_LOGE("mRawIMemInfo is empty");
        return ACDK_RETURN_NULL_OBJ;
    }

    // ====== Local Variable Setting ======

    MINT32 err = ACDK_RETURN_NO_ERROR;
    MUINT8* pImgBufIn = reinterpret_cast<MUINT8*>(mRawIMemInfo.virtAddr);
    MINT32 i4WriteCnt = 0;
    char szFileName[256];
    FILE *pFp;

    // ====== Width & Height Setting ======

    MUINT32 rawWidth = 0, rawHeight = 0;

    setDimension(mode, rawWidth, rawHeight);

    // ====== Write RAW Data ======
    ACDK_LOGD("RAW src VA(%p)", pImgBufIn);
    if (mSensorType == NSCam::SENSOR_TYPE_YUV) {
        if (snprintf(szFileName, sizeof(szFileName),
                "%s/YUVImg_YUY2.yuv", MEDIA_PATH) < 0) {
            ACDK_LOGE("[Error] %s: snprintf failed\n", __func__);
        }
    } else {
        if (mCapType == PURE_RAW8_TYPE || g_dumpRAW == PURE_RAW8_TYPE) {
            if (snprintf(szFileName, sizeof(szFileName),
                    "%s/acdkCapPureRaw8.raw", MEDIA_PATH) < 0) {
                ACDK_LOGE("[Error] %s: snprintf failed\n", __func__);
            }
        } else if (mCapType == PURE_RAW10_TYPE
                    || g_dumpRAW == PURE_RAW10_TYPE) {
            if (snprintf(szFileName, sizeof(szFileName),
                    "%s/acdkCapPureRaw10.raw", MEDIA_PATH) < 0) {
                ACDK_LOGE("[Error] %s: snprintf failed\n", __func__);
            }
        } else if (mCapType == PROCESSED_RAW8_TYPE ||
                    g_dumpRAW == PROCESSED_RAW8_TYPE) {
            if (snprintf(szFileName, sizeof(szFileName),
                    "%s/acdkCapProcRaw8.raw", MEDIA_PATH) < 0) {
                ACDK_LOGE("[Error] %s: snprintf failed\n", __func__);
            }
        } else if (mCapType == PROCESSED_RAW10_TYPE ||
                            g_dumpRAW == PROCESSED_RAW10_TYPE) {
            if (snprintf(szFileName, sizeof(szFileName),
                    "%s/acdkCapProcRaw10.raw" , MEDIA_PATH) < 0) {
                ACDK_LOGE("[Error] %s: snprintf failed\n", __func__);
            }
        } else {
            ACDK_LOGE("mCapType error(%d)", mCapType);
            err = ACDK_RETURN_NULL_OBJ;
            goto saveRAWImgExit;
        }
    }

    pFp = fopen(szFileName, "wb");

    if (NULL == pFp) {
        ACDK_LOGE("Can't open file to save image");
        err = ACDK_RETURN_NULL_OBJ;
        goto saveRAWImgExit;
    }

    i4WriteCnt = fwrite(pImgBufIn, 1, mRawIMemInfo.size, pFp);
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
        err = ACDK_RETURN_API_FAIL;
        goto saveRAWImgExit;
    }

    ACDK_LOGD("Save image file name:%s,w(%u),h(%u)",
                    szFileName, rawWidth, rawHeight);

    if (fclose(pFp)) {
        ACDK_LOGE("[Error] %s: fclose failed\n", __func__);
    }

saveRAWImgExit :

    ACDK_LOGD("-");
    return err;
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
    if (a_u4Ioctl == ACDK_CMD_QV_IMAGE) {
        // ACDK_LOGD("ACDK_CMD_QV_IMAGE");
        // err = quickViewImg(reinterpret_cast<MUINT8*>(puParaIn)
        //                      , (Func_CB)puParaOut);

        ACDK_LOGD("no need to call QV command right now");
    } else if (a_u4Ioctl == ACDK_CMD_RESET_LAYER_BUFFER) {
        ACDK_LOGD("ACDK_CMD_RESET_LAYER_BUFFER");

        err = m_pAcdkSurfaceViewObj->resetLayer(0);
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
    } else if (a_u4Ioctl == ACDK_CMD_SET_OPERATION_MODE) {
        eACDK_OPERA_MODE eOpMode = ACDK_OPT_NONE_MODE;
        MINT32*pOperMode = reinterpret_cast<MINT32*>(puParaIn);
        if (*pOperMode == 1) {
            eOpMode = ACDK_OPT_META_MODE;
        } else if (*pOperMode == 2) {
            eOpMode = ACDK_OPT_FACTORY_MODE;
        }

        err = setOperMode(eOpMode);
        if (err != ACDK_RETURN_NO_ERROR) {
            ACDK_LOGE("ACDK_CMD_SET_OPERATION_MODE fail(0x%x)", err);
        }
    } else if (a_u4Ioctl == ACDK_CMD_SET_SHUTTER_TIME) {
        MINT32*pShutterTime = reinterpret_cast<MINT32*>(puParaIn);
        err = setShutterTime(*pShutterTime);

        if (err != ACDK_RETURN_NO_ERROR) {
            ACDK_LOGE("ACDK_CMD_SET_SHUTTER_TIME fail(0x%x)", err);
        }
    } else if (a_u4Ioctl == ACDK_CMD_GET_SHUTTER_TIME) {
        *(reinterpret_cast<MUINT32*>(puParaOut)) = mGetShutTime;
        ACDK_LOGD("ACDK_CMD_GET_SHUTTER_TIME(%u)",
            *(reinterpret_cast<MUINT32*>(puParaOut)));
    } else if (a_u4Ioctl == ACDK_CMD_GET_CHECKSUM) {
        *(reinterpret_cast<MUINT32*>(puParaOut)) = mGetCheckSumValue;
        ACDK_LOGD("ACDK_CMD_GET_CHECKSUM(%u)",
            *(reinterpret_cast<MUINT32*>(puParaOut)));
    } else if (a_u4Ioctl == ACDK_CMD_GET_AF_INFO) {
        mGetAFInfo = m_pAcdkMhalObj->acdkMhalGetAFInfo();
        *(reinterpret_cast<MUINT32*>(puParaOut)) = mGetAFInfo;
        ACDK_LOGD("ACDK_CMD_GET_AF_INFO(%u)",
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
