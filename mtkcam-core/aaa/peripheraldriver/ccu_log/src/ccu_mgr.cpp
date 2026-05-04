/*
 * MediaTek Inc. (C) 2021. All rights reserved.
 *
 * Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein is
 * confidential and proprietary to MediaTek Inc. and/or its licensors. Without
 * the prior written permission of MediaTek inc. and/or its licensors, any
 * reproduction, modification, use or disclosure of MediaTek Software, and
 * information contained herein, in whole or in part, shall be strictly
 * prohibited.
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
/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE") RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN "AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION,
TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS PRINCIPLES.
 ************************************************************************************************/
#define LOG_TAG "CcuMgr"


#include <pthread.h>
#include <semaphore.h>
#include <sys/prctl.h>
#include <sys/resource.h>
#include <sys/mman.h>
#include <string.h>
#include <stdlib.h>

#include <mtkcam-interfaces/utils/debug/Properties.h>

#include "src/ccu_mgr.h"
#include "src/ccu_udrv.h"
#include "src/ccu_drvutil.h"
#include "src/ccu_log.h"

/*******************************************************************************
*
********************************************************************************/
namespace NSCcuIf {

/**************************************************************************
* Globals
**************************************************************************/

DECLARE_DBG_LOG_VARIABLE(ccu_drv);

static CcuMgr _ccuMgrObj;
static CcuMgr *_ccuMgrSingleton = &_ccuMgrObj;
static int32_t _ccuMgrUserCnt = 0;
static std::mutex _ccuMgrBootMutex;
static std::mutex _ccuMgrInstanceMutex;
static int32_t _ccuBootCnt = 0;
static int32_t _ccuInitCnt = 0;

bool CcuMgr::IsCcuMgrEnabled;

/*******************************************************************************
* Singleton Factory Function
********************************************************************************/

ICcuMgrExt *ICcuMgrExt::createInstance(const char userName[32]) {
    LOG_DBG_BASE(_ccuMgrObj.logEnabled, _ccuMgrObj.mUserModuleId,
        "ICcuMgrExt::createInstance JOB !!\n");

    std::lock_guard<std::mutex> lock((_ccuMgrInstanceMutex));
    LOGM_INF_MUST(_ccuMgrObj.mUserModuleId, "IsCcuMgrEnabled : %d\n",
        CcuMgr::IsCcuMgrEnabled);

    if (CcuMgr::IsCcuMgrEnabled) {
        _ccuMgrUserCnt += 1;
        LOGM_INF_MUST(_ccuMgrObj.mUserModuleId, "CcuMgr User Cnt: %d\n",
            _ccuMgrUserCnt);
        return reinterpret_cast<ICcuMgrExt *>(_ccuMgrSingleton);
    } else {
        return NULL;
    }
}

ICcuMgrPriv *ICcuMgrPriv::createInstance() {
    LOGM_INF_MUST(_ccuMgrObj.mUserModuleId, "Accuire _ccuMgrInstanceMutex...");
    std::lock_guard<std::mutex> lock((_ccuMgrInstanceMutex));
    LOGM_INF_MUST(_ccuMgrObj.mUserModuleId, "IsCcuMgrEnabled: %d\n",
        CcuMgr::IsCcuMgrEnabled);

    if (CcuMgr::IsCcuMgrEnabled) {
        _ccuMgrUserCnt += 1;
        LOGM_INF_MUST(_ccuMgrObj.mUserModuleId, "CcuMgr User Cnt: %d\n",
            _ccuMgrUserCnt);
        return reinterpret_cast<ICcuMgrPriv *>(_ccuMgrSingleton);
    } else {
        return NULL;
    }
}

static void _destroyCcuMgr() {
    std::lock_guard<std::mutex> lock((_ccuMgrInstanceMutex));
    _ccuMgrUserCnt -= 1;
    LOGM_INF_MUST(_ccuMgrObj.mUserModuleId, "CcuMgr User Cnt: %d\n",
        _ccuMgrUserCnt);
}

void ICcuMgrExt::destroyInstance(void) {
    LOGM_INF_MUST(_ccuMgrObj.mUserModuleId, "+\n");
    _destroyCcuMgr();
    LOGM_INF_MUST(_ccuMgrObj.mUserModuleId, "-\n");
}

void ICcuMgrPriv::destroyInstance(void) {
    LOGM_INF_MUST(_ccuMgrObj.mUserModuleId, "+\n");
    _destroyCcuMgr();
    LOGM_INF_MUST(_ccuMgrObj.mUserModuleId, "-\n");
}

/******************************************************************************
* Constructor/Destructor
*******************************************************************************/
CcuMgr::CcuMgr() {
    int32_t logtag;

    logtag = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.ulog.details", 0xFFFFFFFF);

    logEnabled = ((logtag & LAYER_CCU) != 0);
    if (logEnabled)
        CCU_MODULE_ID(logtag, mUserModuleId);

    LOG_DBG("CcuMgr::CcuMgr() JOB !!\n");

#if defined(CCU_IS_USER_LOAD)
    DBG_LOG_SET_IS_USER_LOAD();
    LOG_INF_MUST("detected user load in CcuMgr constructor\n");
#endif
    DBG_LOG_CONFIG(ccuif, ccu_drv);
    LOG_DBG("CcuMgr constructor\n");
    _checkCcuEnable();
}

CcuMgr::~CcuMgr() {
    LOG_DBG("CcuMgr destructor\n");
    if (_ccuBootCnt > 0) {
        m_pDrvCcu->_destroyCcuWorkerThread();
        m_pDrvCcu->uninit();
    }
}

/******************************************************************************
* Public Functions
*******************************************************************************/
int CcuMgr::ccuBoot() {
    std::lock_guard<std::mutex> lock((_ccuMgrBootMutex));

    bool rlt;

    LOG_DBG_MUST("+: bootCnt(%d)\n", _ccuBootCnt);

    if (_ccuBootCnt == 0) {
        if (!CcuMgr::IsCcuMgrEnabled) {
            LOG_INF_MUST("CCUMgr is not enabled, exit\n");
            return 0;
        }
        m_pDrvCcu = reinterpret_cast<CcuDrvImp*>(CcuDrvImp::createInstance());
        if ( NULL == m_pDrvCcu )
            LOG_ERR("createInstance(CCU_A)return %p", m_pDrvCcu);

        if (m_pDrvCcu->init())
            m_pDrvCcu->_createCcuWorkerThread();
        // create worker thread
    } else {
        LOG_DBG_MUST("already booted, skip boot, booCnt(%d)\n", _ccuBootCnt);
    }

    _ccuBootCnt = _ccuBootCnt + 1;

    if (_ccuBootCnt > TG_COUNT_SUPPORTED) {
        LOG_ERR("ccuBootCnt exceeds supportedCnt, bootCnt(%d), support(%d)\n",
            _ccuBootCnt, TG_COUNT_SUPPORTED);
        m_pDrvCcu->TriggerAee("CCU boot count over supported count");
    }

    LOG_DBG_MUST("-: bootCnt(%d)\n", _ccuBootCnt);

    return 0;
}

int CcuMgr::ccuShutdown() {
    std::lock_guard<std::mutex> lock((_ccuMgrBootMutex));

    bool rlt;

    LOG_DBG_MUST("+: booCnt(%d)\n", _ccuBootCnt);

    if (_ccuBootCnt == 1) {
        if (!CcuMgr::IsCcuMgrEnabled) {
            LOG_INF_MUST("CCUMgr is not enabled, exit");
            return 0;
        }

        m_pDrvCcu->_destroyCcuWorkerThread();

        if (!m_pDrvCcu->uninit()) {
            LOG_ERR("m_pDrvCcu->uninit() failed");
        }
    } else {
        LOG_DBG_MUST("another working or illegal shutdown, booCnt(%d)\n",
            _ccuBootCnt);
    }

    _ccuBootCnt = _ccuBootCnt - 1;

    if (_ccuBootCnt < 0) {
        LOG_ERR("ccuBootCnt < 0, caller should check flow: bootCnt(%d)\n",
            _ccuBootCnt);
        m_pDrvCcu->TriggerAee("CCU boot count less than zero");
    }
    LOG_DBG_MUST("-: booCnt(%d)\n", _ccuBootCnt);

    return 0;
}

/******************************************************************************
* Private Functions
*******************************************************************************/
void CcuMgr::_checkCcuEnable() {
    CcuMgr::IsCcuMgrEnabled = false;

    int32_t value = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.ccu_mgr_ccu.enable", 1);
    CcuMgr::IsCcuMgrEnabled = value;
}

};  // namespace NSCcuIf
