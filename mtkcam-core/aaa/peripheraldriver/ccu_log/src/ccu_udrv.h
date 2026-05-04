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

/**
    this module support only CCU + DIP only.
    other module like FDVT CCUSV UNI... etc. need to re-pack its owner module via inheriting this module
*/
#ifndef AAA_PERIPHERALDRIVER_CCU_LOG_SRC_CCU_UDRV_H_
#define AAA_PERIPHERALDRIVER_CCU_LOG_SRC_CCU_UDRV_H_

#include <semaphore.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/std/ULogDef.h>

#include <mutex>
#include <memory>

// For AEE function
#include "src/ccu_aee_mgr.h"
#include "src/ccu_drv.h"


#define CCU_CTRL_BUF_TOTAL_SIZE  ((2 * 128 * 1024) + (16 *1024) + (8 * 1024))


// enumerates HW reg/mem that will map to user-space in CCU driver
typedef enum {
    CCU_DMEM = 0,
    CCU_MAX,
    MAX_CCU_HW_MODULE = CCU_MAX
}CCU_HW_MODULE;

class CcuDrvImp {
 public:
    ~CcuDrvImp(void) {}
    CcuDrvImp(void);

    static void* ApTaskWorkerThreadLoop(void *arg);
    static CcuDrvImp*  createInstance();
    void destroyInstance(void) {}

    // system life-cycle control functions
    bool init();
    bool uninit();

    // utility
    void PrintReg();
    void PrintDdrBuffer();
    void DumpSramLog(char *logStr);
    void DumpRegister(char *dump_addr);
    void DumpDramLog();
    void PrintCcuLogByIdx(char *logStr, bool mustPrint = false);
    void TriggerAee(char *msg);
    void _createCcuWorkerThread();
    void _destroyCcuWorkerThread();
    bool _allocLogBuf();
    bool _deallocLogBuf();
    bool _setLogLevel();
    bool _importLogBuf();
    bool _cleanLogBuf();
    bool logEnabled;
    NSCam::Utils::ULog::ModuleId  mUserModuleId;

 private:
    int32_t m_RprocFd;
    uint32_t m_CcuLogBaseOffset;
    std::mutex m_CcuInitMutex;
    mtk_ccu_buffer m_LogBuf;
    // ion_user_handle_t m_LogBufHandle;
    std::shared_ptr<mcam::IImageBuffer> m_LogBufHandle;

    uint32_t m_log_level;
    uint32_t m_log_taglevel;
    pthread_t m_CcuWorkerThread;
    volatile bool isPowerOn;
    volatile bool m_taskWorkerThreadReady;
    volatile bool m_taskWorkerThreadEnd;
    uint64_t ktime;
    uint32_t gtick;

    bool _openCcuKdrv();
    bool _closeCcuKdrv();
    bool _realUninit();
    bool _waitRprocIrq(mtk_ccu_buffer* log_buffer);
    void _parseAndPrintCcuLog(char *logStr,
        uint32_t *logTail, bool mustPrint = false);
    bool _parsenextloginfo(uint32_t **ccuLOGBasePtr,
        unsigned char &log_para_num, unsigned char &log_str_len,
        bool print_log_all, const uint32_t *logTail);
};

#endif  // AAA_PERIPHERALDRIVER_CCU_LOG_SRC_CCU_UDRV_H_
