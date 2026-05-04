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
#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "CcuDrv"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <fcntl.h>

#include <linux/mman-proprietary.h>
#include <linux/dma-buf.h>

#include <pthread.h>
#include <semaphore.h>
#include <sys/prctl.h>
#include <sys/resource.h>

#include <sys/stat.h>
#include <sys/mman.h>

#include <memory>

#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "src/ccu_drv.h"
#include "src/ccu_udrv.h"
#include "src/ccu_drvutil.h"

#undef   DBG_LOG_TAG
#define  DBG_LOG_TAG        LOG_TAG
#include "src/ccu_log.h"
DECLARE_DBG_LOG_VARIABLE(ccu_drv);


using mcam::IImageBuffer;
using mcam::IImageBufferHeap;
using mcam::IImageBufferAllocator;
using mcam::IImageBufferHeapFactory;
// constant definitions
#define CCU_RPROC_DRV_DEV_NAME            "/dev/ccu_rproc"

// CCU log parser definitions
#define LOG_NORMAL_HEADER 0xCCCC
#define LOG_MUST_HEADER 0xBBBB
#define LOG_ENDEND 0xDDDDDDDD

// Singleton definition
static CcuDrvImp gCcuDrvObj;

// Buffers for dump SRAM log

static void _get_log_taglevel(uint32_t *log_taglevel);
// static void _iommu_config();
/*******************************************************************************
* Public Functions
********************************************************************************/
CcuDrvImp::CcuDrvImp() {
    int32_t logtag;

    logtag = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.ulog.details", 0xFFFFFFFF);

    logEnabled = ((logtag & LAYER_CCU) != 0);
    if (logEnabled)
        CCU_MODULE_ID(logtag, mUserModuleId);

    DBG_LOG_CONFIG(drv, ccu_drv);
    LOG_VRB("getpid[0x%08x],gettid[0x%08x]", getpid(), gettid());
    m_RprocFd = -1;
}

CcuDrvImp* CcuDrvImp::createInstance() {
    return &gCcuDrvObj;
}

bool CcuDrvImp::init() {
    bool ret = true;
    uint8_t *ccuDmemBasePtr = NULL;
    // int32_t logtag;

    // logtag = NSCam::Utils::Properties::property_get_int32(
    //     "vendor.debug.camera.ulog.details", 0xFFFFFFFF);

    // logEnabled = ((logtag & LAYER_CCU) != 0);
    // if (logEnabled)
    //     CCU_MODULE_ID(logtag, mUserModuleId);

#if defined(CCU_IS_USER_LOAD)
    DBG_LOG_SET_IS_USER_LOAD();
    DBG_LOG_SET_DEFAULT_LV3();
    LOG_INF_MUST("supress CCU detailed logs in user load.\n");
#endif
    DBG_LOG_CONFIG(drv, ccu_drv);
    std::lock_guard<std::mutex> lock((this->m_CcuInitMutex));

    // Open ccu device
    if (!_openCcuKdrv()) {
        ret = false;
        goto EXIT;
    }
    LOG_DBG("CCU kernel open ok, fd:%d.\n", this->m_RprocFd);

    m_log_level = (ccu_drv_DbgLogEnable_VERBOSE)?
    6 : (ccu_drv_DbgLogEnable_DEBUG)? 5 : (ccu_drv_DbgLogEnable_INFO)? 4 : 0;
    m_log_taglevel = 0;
    _get_log_taglevel(&m_log_taglevel);
    _setLogLevel();
    LOG_INF_MUST("m_log_level %x\n", m_log_level);

    if (!_allocLogBuf()) {
        LOG_ERR("allocate ccu log buf failed");
        ret = false;
        goto EXIT;
    }

EXIT:
    if (!ret)
        this->_realUninit();

    return ret;
}
#define ionUsage \
    (mcam::eBUFFER_USAGE_SW_READ_OFTEN | mcam::eBUFFER_USAGE_SW_WRITE_RARELY \
        | mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE)
bool CcuDrvImp::_allocLogBuf() {
    int ret;
    m_LogBuf.size = CCU_CTRL_BUF_TOTAL_SIZE;
    m_LogBuf.fd = m_RprocFd;
    m_LogBuf.va = reinterpret_cast<char *>(mmap(NULL, m_LogBuf.size,
        (PROT_READ | PROT_WRITE | PROT_NOCACHE), MAP_SHARED, m_LogBuf.fd, 0));

    LOG_DBG("alloc ion:va %p share_fd %d\n", m_LogBuf.va, m_LogBuf.fd);
    if (m_LogBuf.va != MAP_FAILED) {
            return true;
    } else {
        LOG_ERR("fail to get buffer virtual address");
        return false;
    }
}

bool CcuDrvImp::_deallocLogBuf() {
    int ret;

    if (m_LogBuf.va) {
        ret = munmap(m_LogBuf.va, m_LogBuf.size);
        if (ret < 0) {
            LOG_ERR("munmap fail: %p\n", m_LogBuf.va);
            return false;
        }
        m_LogBuf.va = NULL;
    }
    return true;
}

bool CcuDrvImp::_setLogLevel() {
    uint32_t log_level[2] = {m_log_level, m_log_taglevel};

    if (this->m_RprocFd < 0)
        return false;

    int ret = ioctl(this->m_RprocFd, MTK_CCU_IOCTL_SET_LOG_LEVEL, log_level);

    if (ret < 0) {
        LOG_ERR("MTK_CCU_IOCTL_SET_LOG_LEVEL failed: %d", ret);
        return false;
    }
    return true;
}

bool CcuDrvImp::uninit() {
    std::lock_guard<std::mutex> lock((this->m_CcuInitMutex));

    return this->_realUninit();
}

#define CCU_WAIT_HALT_TIMOUT_SPEC 3000

static int js_cnt = -1;

void CcuDrvImp::DumpSramLog(char *logStr) {
    uint32_t *ccuLogPtr_1 = reinterpret_cast<uint32_t *>(logStr);
    uint32_t *ccuLogPtr_2 = ccuLogPtr_1 + CCU_LOG_SIZE/4;
    // uint32_t *isrLogPtr = ccuLogPtr_2 + CCU_LOG_SIZE/4;

    LOG_WRN("=============== CCU INTERNAL LOG DUMP START ===============\n");

    ccuLogPtr_1[CCU_LOG_SIZE/4 -1] = LOG_ENDEND;
    ccuLogPtr_2[CCU_LOG_SIZE/4 -1] = LOG_ENDEND;
    // isrLogPtr[CCU_ISR_LOG_SIZE/4 -1] = LOG_ENDEND;
    LOG_WRN("logStr: 0x%p\n", logStr);

    LOG_WRN("---------CHUNK 1-----------\n");
    _parseAndPrintCcuLog(reinterpret_cast<char *>(ccuLogPtr_1),
        ccuLogPtr_1 + CCU_LOG_SIZE/4, true);
    LOG_WRN("---------CHUNK 2-----------\n");
    _parseAndPrintCcuLog(reinterpret_cast<char *>(ccuLogPtr_2),
        ccuLogPtr_2 + CCU_LOG_SIZE/4, true);
    // LOG_WRN("---------ISR LOG-----------\n");
    // _parseAndPrintCcuLog(reinterpret_cast<char *>(isrLogPtr),
    //     isrLogPtr + CCU_ISR_LOG_SIZE/4, true);

    LOG_WRN("=============== CCU INTERNAL LOG DUMP END ===============\n");
}

void CcuDrvImp::DumpRegister(char *dump_addr) {
    uint32_t *ccu_dump_addr = reinterpret_cast<uint32_t *>(dump_addr);
    uint32_t ccu_base = *ccu_dump_addr;
    uint32_t dump_size = 0x5f0;
    ccu_dump_addr += 4;
    LOG_WRN("dump_addr: %p\n", dump_addr);
    LOG_WRN("ccu_base: 0x%08x, dump_size: 0x%08x\n", ccu_base, dump_size);

    for (int i = 0; i < dump_size/16; ++i) {
        LOG_WRN("0x%08x: 0x%08x ,0x%08x ,0x%08x ,0x%08x\n",
            ccu_base + i*16,
            *(ccu_dump_addr),
            *(ccu_dump_addr + 1),
            *(ccu_dump_addr + 2),
            *(ccu_dump_addr + 3));
        ccu_dump_addr += 4;
    }
}

void CcuDrvImp::TriggerAee(char *msg) {
    AEE_ASSERT_CCU_USER(msg);
}

void CcuDrvImp::PrintCcuLogByIdx(char *logStr, bool mustPrint) {
    LOG_DBG("+:logBufIdx(%p), mustPrint(%d)\n", logStr, mustPrint);
    // put LOG_END into the tail of buffer
    *reinterpret_cast<uint32_t *>(logStr + SIZE_128KB - 4) = LOG_ENDEND;
    // call to real parse & print function
    _parseAndPrintCcuLog(logStr,
        reinterpret_cast<uint32_t *>(logStr + SIZE_128KB), mustPrint);
}

void* CcuDrvImp::ApTaskWorkerThreadLoop(void *arg) {
    CcuDrvImp *_this = reinterpret_cast<CcuDrvImp*>(arg);
    bool ret;

    LOG_DBG_BASE(gCcuDrvObj.logEnabled, gCcuDrvObj.mUserModuleId,
        "ApTaskWorkerThreadLoop+:\n");

    _this->m_taskWorkerThreadReady = true;
    LOG_VRB_BASE(gCcuDrvObj.logEnabled, gCcuDrvObj.mUserModuleId,
        "m_taskWorkerThreadReady addr: %p\n",
        &(_this->m_taskWorkerThreadReady));
    LOG_VRB_BASE(gCcuDrvObj.logEnabled, gCcuDrvObj.mUserModuleId,
        "m_taskWorkerThreadReady val: %d\n", _this->m_taskWorkerThreadReady);

    do {
        // check if ap task thread should terminate
        if (_this->m_taskWorkerThreadEnd) {
            LOG_DBG_BASE(gCcuDrvObj.logEnabled, gCcuDrvObj.mUserModuleId,
                "m_taskWorkerThreadEnd\n");
            break;
        }

        LOG_VRB_BASE(gCcuDrvObj.logEnabled, gCcuDrvObj.mUserModuleId,
            "call _waitIrq() to wait ccu interrupt...\n");

        mtk_ccu_buffer log_buffer;

        ret = _this->_waitRprocIrq(&log_buffer);
        if (_this->m_taskWorkerThreadEnd) {
            LOG_DBG_BASE(gCcuDrvObj.logEnabled, gCcuDrvObj.mUserModuleId,
                "m_taskWorkerThreadEnd\n");
            break;
        }

        _this->ktime = log_buffer.ktime;
        _this->gtick = log_buffer.gtick;

        if (false == ret) {
                    LOG_ERR_BASE(gCcuDrvObj.logEnabled,
                        gCcuDrvObj.mUserModuleId, "_waitIrq fail\n");
        } else {
            LOG_DBG_BASE(gCcuDrvObj.logEnabled, gCcuDrvObj.mUserModuleId,
                "_waitIrq done, cnt(%d), idx(%d) fd(%d) sz(%d) ofst(%d)\n",
                ++js_cnt, log_buffer.buf_idx, log_buffer.fd,
                log_buffer.size, log_buffer.offset);

            if (log_buffer.buf_idx != 0) {
                // get buffer virtual address
                log_buffer.va = _this->m_LogBuf.va + log_buffer.offset;
                if (log_buffer.va == NULL) {
                    LOG_WRN_BASE(gCcuDrvObj.logEnabled,
                        gCcuDrvObj.mUserModuleId,
                        "fail to get buffer virtual address");
                }
            }

            if (1 == log_buffer.buf_idx) {
                // 1 means dump 1st log buffer (index 0)
                _this->PrintCcuLogByIdx(log_buffer.va);
            } else if (2 == log_buffer.buf_idx) {
                // 2 means dump 2nd log buffer (index 1)
                _this->PrintCcuLogByIdx(log_buffer.va);
            } else if ( -1 == log_buffer.buf_idx ) {
                // -1 means assert occured
                LOG_WRN_BASE(gCcuDrvObj.logEnabled, gCcuDrvObj.mUserModuleId,
                    "===== CCU ASSERT LOG DUMP: LOGBUF[0] =====\n");
                LOG_WRN_BASE(gCcuDrvObj.logEnabled, gCcuDrvObj.mUserModuleId,
                    "===== CCU LOG DUMP START =====\n");
                _this->PrintCcuLogByIdx(log_buffer.va, true);
                LOG_WRN_BASE(gCcuDrvObj.logEnabled, gCcuDrvObj.mUserModuleId,
                    "===== CCU ASSERT LOG DUMP: LOGBUF[1] =====\n");
                _this->PrintCcuLogByIdx(log_buffer.va + SIZE_128KB, true);
                LOG_WRN_BASE(gCcuDrvObj.logEnabled, gCcuDrvObj.mUserModuleId,
                    "===== CCU LOG DUMP END =====\n");
                _this->DumpSramLog(log_buffer.va + OFFSET_SRAMLOG);
                LOG_WRN_BASE(gCcuDrvObj.logEnabled, gCcuDrvObj.mUserModuleId,
                    "===== CCU Register END =====\n");
                _this->DumpRegister(log_buffer.va + OFFSET_REGDUMP);
                AEE_ASSERT_CCU_USER("CCU ASSERT\n");
            } else if (-2 == log_buffer.buf_idx) {
                // -2 means warning occured
                LOG_WRN_BASE(gCcuDrvObj.logEnabled, gCcuDrvObj.mUserModuleId,
                    "===== CCU WARNING LOG DUMP: LOGBUF[0] =====\n");
                _this->PrintCcuLogByIdx(log_buffer.va, true);
                LOG_WRN_BASE(gCcuDrvObj.logEnabled, gCcuDrvObj.mUserModuleId,
                    "===== CCU WARNING LOG DUMP: LOGBUF[1] =====\n");
                _this->PrintCcuLogByIdx(log_buffer.va + SIZE_128KB, true);
            } else if (0 == log_buffer.buf_idx) {
                // magic number 0x00aabb00 means no msg from CCU to APMCU
                LOG_VRB_BASE(gCcuDrvObj.logEnabled, gCcuDrvObj.mUserModuleId,
                    "no irq_task: %d\n", log_buffer.buf_idx);
            } else {
                LOG_ERR_BASE(gCcuDrvObj.logEnabled, gCcuDrvObj.mUserModuleId,
                    "unknow irq_task: %d\n", log_buffer.buf_idx);
            }
        }
    } while (1);

    LOG_DBG_BASE(gCcuDrvObj.logEnabled, gCcuDrvObj.mUserModuleId,
        "ApTaskWorkerThreadLoop-:\n");

    return NULL;
}

/*******************************************************************************
* Private Functions
********************************************************************************/
bool CcuDrvImp::_closeCcuKdrv() {
    if (this->m_RprocFd >= 0) {
        close(this->m_RprocFd);
        this->m_RprocFd = -1;
    }

    return true;
}

bool CcuDrvImp::_openCcuKdrv() {
    if (this->m_RprocFd >= 0) {
        LOG_DBG_MUST("CCU RPROC kernel already opened.\n");
    } else {
        this->m_RprocFd = open(CCU_RPROC_DRV_DEV_NAME, O_RDWR);
        if (this->m_RprocFd < 0) {
            LOG_WRN("CCU kernel 1st open fail, errno(%d):%s.",
                errno, strerror(errno));
            // Try again, using "Read Only".
            this->m_RprocFd = open(CCU_RPROC_DRV_DEV_NAME, O_RDONLY);
            if (this->m_RprocFd < 0) {
                LOG_WRN("CCU kernel 2nd open fail, errno(%d):%s.",
                    errno, strerror(errno));
                return false;
            }
        }
    }

    return true;
}

bool CcuDrvImp::_realUninit() {
    bool ret = true;

    LOG_DBG_MUST("+\n");

    _deallocLogBuf();

    this->_closeCcuKdrv();

EXIT:

    LOG_INF_MUST("CcuDrvImp uinitial done gracefully\n");
    return ret;
}

bool CcuDrvImp::_waitRprocIrq(mtk_ccu_buffer* log_buffer) {
    int32_t Ret = 0;

    LOG_DBG(" + _waitRprocIrq.\n");

    memset(log_buffer, 0, sizeof(mtk_ccu_buffer));

    LOG_DBG("MTK_CCU_IOCTL_WAIT_IRQ ioctl call\n");

    if (this->m_RprocFd < 0)
        return false;

    Ret = ioctl(this->m_RprocFd, MTK_CCU_IOCTL_WAIT_IRQ, log_buffer);


    if (Ret < 0) {
        LOG_ERR("CCU_WAIT_IRQ fail(%d). fd(0x%08x), offset(%d) log(%d).\n",
            Ret,  log_buffer->fd, log_buffer->offset, log_buffer->buf_idx);
        return false;
    }


    return true;
}

void CcuDrvImp::_createCcuWorkerThread() {
    LOG_DBG("_createCcuWorkerThread+\n");

    this->m_taskWorkerThreadReady = false;
    this->m_taskWorkerThreadEnd = false;

    pthread_create(&m_CcuWorkerThread, NULL, ApTaskWorkerThreadLoop, this);
    pthread_setname_np(m_CcuWorkerThread, "ccu_worker");

    LOG_DBG_MUST("m_taskWorkerThreadReady addr: %p\n",
        &(this->m_taskWorkerThreadReady));
    while (this->m_taskWorkerThreadReady != true)
        usleep(500);

    LOG_DBG_MUST("m_taskWorkerThreadReady: %d\n",
        this->m_taskWorkerThreadReady);

    LOG_DBG("_createCcuWorkerThread-\n");
}

void CcuDrvImp::_destroyCcuWorkerThread() {
    int32_t temp = 0;

    LOG_DBG("+\n");
    if (this->m_taskWorkerThreadReady != true)
         return;

    this->m_taskWorkerThreadEnd = true;
    this->m_taskWorkerThreadReady = false;
    if (this->m_RprocFd < 0)
        return;

    if (ioctl(this->m_RprocFd, MTK_CCU_IOCTL_FLUSH_LOG, &temp) < 0)
        LOG_ERR("CCU_IOCTL_FLUSH_LOG\n");

    pthread_join(m_CcuWorkerThread, NULL);

    LOG_DBG("-\n");
}

bool CcuDrvImp::_parsenextloginfo(uint32_t **ccuLOGBasePtr,
    unsigned char &log_para_num, unsigned char &log_str_len,
    bool print_log_all, const uint32_t *logTail) {
    uint32_t log_header_id;
    uint32_t log_header = *(*ccuLOGBasePtr)++;

    while (1) {
        log_header_id = log_header>>16;
        log_para_num = 0;
        log_str_len = ((log_header &0xFF)+3) & 0xFC;
        if (log_header_id == LOG_NORMAL_HEADER) {
            if (print_log_all) {
                break;
            } else {
                // do not print the log, jump to next log packet.
                if ((*ccuLOGBasePtr) >
                    (logTail - (log_para_num + (log_str_len>>2)))) {
                    LOG_WRN("LOG exceed num(%d),len(%d)",
                        log_para_num, log_str_len);
                    LOG_WRN("(*ccuLOGBasePtr) : 0x%p logTail : 0x%p",
                        (*ccuLOGBasePtr), logTail);
                    return false;
                }
                (*ccuLOGBasePtr) +=(log_para_num + (log_str_len>>2));
                log_header = *(*ccuLOGBasePtr)++;
            }
        } else if (log_header_id == LOG_MUST_HEADER) {
            break;
        } else if (log_header == LOG_ENDEND) {
            return false;
        } else {
            log_header = *(*ccuLOGBasePtr)++;
        }
    }
    return true;
}

void CcuDrvImp::_parseAndPrintCcuLog(char *logStr,
    uint32_t *logTail, bool mustPrint) {
    #define LOG_LEN_LIMIT 800
    #define KTIME_LEN 32
    static char logBuf[LOG_LEN_LIMIT + 1];

    int logSegCnt = 0;
    uint32_t *ccuLOGBasePtr = reinterpret_cast<uint32_t *>(logStr);
    char log_str[256] = {0};
    uint32_t log_value[8] = {0};
    uint32_t log_header;
    uint32_t tick;
    double dktime, dktime_msg;

    unsigned char log_para_num, log_str_len;
    char plog_out_str[LOG_LEN_LIMIT + 1] = {0};
    uint32_t log_offset = 0;
    int ktime_str_len;
    char ktime_str[KTIME_LEN];

    bool printing = true;
    bool print_log_all = false;;

    if ((mustPrint == true) || (ccu_drv_DbgLogEnable_DEBUG)
        || (ccu_drv_DbgLogEnable_VERBOSE))
        print_log_all = true;

    dktime = (static_cast<double>(this->ktime)/1000000000);

    while (printing) {
LOG_CONTINUE :

        // log_header=*ccuLOGBasePtr++;
        if (_parsenextloginfo(&ccuLOGBasePtr, log_para_num,
            log_str_len, print_log_all, logTail) == false)
            goto LOG_EXIT;

        log_offset = 0;

        while (1) {
            if (log_para_num > 8) {
                ccuLOGBasePtr++;
                goto LOG_CONTINUE;
            }

            for (int i = 0; i < log_para_num; i++) {
                if (*ccuLOGBasePtr != LOG_ENDEND)
                    log_value[i] = *ccuLOGBasePtr++;
                else
                    goto LOG_EXIT;
            }

            char *ccuLOGstringPtr = reinterpret_cast<char *>(ccuLOGBasePtr);

            for (int i = 0; i < log_str_len; i+=4) {
                if (*reinterpret_cast<uint32_t *>(ccuLOGstringPtr)
                    != LOG_ENDEND) {
                    log_str[i] = *ccuLOGstringPtr++;
                    log_str[i+1] = *ccuLOGstringPtr++;
                    log_str[i+2] = *ccuLOGstringPtr++;
                    log_str[i+3] = *ccuLOGstringPtr++;
                } else {
                    goto LOG_EXIT;
                }
            }

            if (ccuLOGBasePtr > logTail - ((log_str_len>>2))) {
                LOG_WRN("LOG exceed num(%d),len(%d)",
                    log_para_num, log_str_len);
                LOG_WRN("(*ccuLOGBasePtr) : 0x%x logTail : 0x%p",
                    (*ccuLOGBasePtr), logTail);
                goto LOG_EXIT;
            }
            ccuLOGBasePtr += (log_str_len>>2);

            if (log_offset + log_str_len + 4*log_para_num> (LOG_LEN_LIMIT-64)) {
                *(plog_out_str+log_offset)='\0';

                if (mustPrint) {
                    LOG_WRN("ccuLOGBasePtr : 0x%p str_len(%d) logTail(0x%p)\n",
                        ccuLOGBasePtr, log_str_len, logTail);
                    LOG_WRN("\n----- DUMP SEG[%d] -----\n%s",
                        logSegCnt, plog_out_str);
                } else {
                    LOG_INF("ccuLOGBasePtr : 0x%p str_len(%d) logTail(0x%p)\n",
                        ccuLOGBasePtr, log_str_len, logTail);
                    LOG_INF("\n%s", plog_out_str);
                }

                log_offset = 0;
                logSegCnt++;
            }

            int logValue_idx = 0;

            tick = (uint32_t)strtoll(log_str, NULL, 10);
            dktime_msg = dktime-(static_cast<double>(this->gtick-tick)/
                                 13000000);
            snprintf(ktime_str, KTIME_LEN, "[%f]", dktime_msg);
            ktime_str_len = strlen(ktime_str);
            for (int i = 0; i < ktime_str_len; ++i)
                plog_out_str[log_offset++] = ktime_str[i];

            for (unsigned char i = 0; i < log_str_len; i++) {
                if ((*(log_str+i) != '#') && (log_offset < LOG_LEN_LIMIT - 1)) {
                    *(plog_out_str+log_offset)=*(log_str+i);
                    log_offset += 1;
                }
            }

            // log_header=*ccuLOGBasePtr++;
            if (_parsenextloginfo(&ccuLOGBasePtr, log_para_num, log_str_len,
                print_log_all, logTail) == false)
                goto LOG_EXIT;
        }

LOG_EXIT :
        *(plog_out_str+log_offset)='\0';

        if (mustPrint)
            LOG_WRN("\n----- DUMP SEG[%d] -----\n%s", logSegCnt, plog_out_str);
        else
            LOG_INF("\n%s", plog_out_str);
        printing = false;
    }

    #undef LOG_LEN_LIMIT
    #undef KTIME_LEN
}

static void _get_log_taglevel(MUINT32 *log_taglevel) {
    int32_t logvalue;  // 32bit

    LOGM_INF_MUST(gCcuDrvObj.mUserModuleId, "log_taglevelpre %x\n",
        *log_taglevel);
    *log_taglevel = 0;
    // notify : tag number cannot over 16 now use reserve first
    logvalue = NSCam::Utils::Properties::property_get_int32(
        "vendor.drv.ccu.log.reserve1", DISABLE_S);/*15*/
    *log_taglevel = (*log_taglevel & ~(CCU_LOG_MASK(CCU_RESERVE1_LOGTAG))) |
        (logvalue << CCU_LOG_MASK_OFFSET(CCU_RESERVE1_LOGTAG));

    logvalue = NSCam::Utils::Properties::property_get_int32(
        "vendor.drv.ccu.log.camsys", DISABLE_S);/*14*/
    *log_taglevel = (*log_taglevel & ~(CCU_LOG_MASK(CCU_CAMSYS_LOGTAG))) |
        (logvalue << CCU_LOG_MASK_OFFSET(CCU_CAMSYS_LOGTAG));

    logvalue = NSCam::Utils::Properties::property_get_int32(
        "vendor.drv.ccu.log.verbose", DISABLE_S);/*13*/
    *log_taglevel = (*log_taglevel & ~(CCU_LOG_MASK(CCU_VERBOSE_LOGTAG))) |
        (logvalue << CCU_LOG_MASK_OFFSET(CCU_VERBOSE_LOGTAG));

    logvalue = NSCam::Utils::Properties::property_get_int32(
        "vendor.drv.ccu.log.ccui2c", IGNORE_S);/*12*/
    *log_taglevel = (*log_taglevel & ~(CCU_LOG_MASK(CCU_I2C_LOGTAG))) |
        (logvalue << CCU_LOG_MASK_OFFSET(CCU_I2C_LOGTAG));

    logvalue = NSCam::Utils::Properties::property_get_int32(
        "vendor.drv.ccu.log.ccultmalgo", DISABLE_S);/*11*/
    *log_taglevel = (*log_taglevel & ~(CCU_LOG_MASK(CCU_LTM_ALGO_LOGTAG))) |
        (logvalue << CCU_LOG_MASK_OFFSET(CCU_LTM_ALGO_LOGTAG));

    logvalue = NSCam::Utils::Properties::property_get_int32(
        "vendor.drv.ccu.log.ccufsctrl", IGNORE_S);/*10*/
    *log_taglevel = (*log_taglevel & ~(CCU_LOG_MASK(CCU_FSCTRL_LOGTAG))) |
        (logvalue << CCU_LOG_MASK_OFFSET(CCU_FSCTRL_LOGTAG));

    logvalue = NSCam::Utils::Properties::property_get_int32(
        "vendor.drv.ccu.log.ccuafsyncalgo", DISABLE_S);/*9*/
    *log_taglevel = (*log_taglevel & ~(CCU_LOG_MASK(CCU_AF_SYNC_ALGO_LOGTAG))) |
        (logvalue << CCU_LOG_MASK_OFFSET(CCU_AF_SYNC_ALGO_LOGTAG));

    logvalue = NSCam::Utils::Properties::property_get_int32(
        "vendor.drv.ccu.log.ccuafalgo", PRINT_S);/*8*/
    *log_taglevel = (*log_taglevel & ~(CCU_LOG_MASK(CCU_AF_ALGO_LOGTAG))) |
        (logvalue << CCU_LOG_MASK_OFFSET(CCU_AF_ALGO_LOGTAG));

    logvalue = NSCam::Utils::Properties::property_get_int32(
        "vendor.drv.ccu.log.ccuflowaf", IGNORE_S);/*7*/
    *log_taglevel = (*log_taglevel & ~(CCU_LOG_MASK(CCU_AF_FLOW_LOGTAG))) |
        (logvalue << CCU_LOG_MASK_OFFSET(CCU_AF_FLOW_LOGTAG));

    logvalue = NSCam::Utils::Properties::property_get_int32(
        "vendor.drv.ccu.log.ccuaesyncalgo", DISABLE_S);/*6*/
    *log_taglevel = (*log_taglevel & ~(CCU_LOG_MASK(CCU_AE_SYNC_ALGO_LOGTAG))) |
        (logvalue << CCU_LOG_MASK_OFFSET(CCU_AE_SYNC_ALGO_LOGTAG));

    logvalue = NSCam::Utils::Properties::property_get_int32(
        "vendor.drv.ccu.log.ccuaealgo", DISABLE_S);/*5*/
    *log_taglevel = (*log_taglevel & ~(CCU_LOG_MASK(CCU_AE_ALGO_LOGTAG))) |
        (logvalue << CCU_LOG_MASK_OFFSET(CCU_AE_ALGO_LOGTAG));

    logvalue = NSCam::Utils::Properties::property_get_int32(
        "vendor.drv.ccu.log.ccuflowae", IGNORE_S);/*4*/
    *log_taglevel = (*log_taglevel & ~(CCU_LOG_MASK(CCU_AE_FLOW_LOGTAG))) |
        (logvalue << CCU_LOG_MASK_OFFSET(CCU_AE_FLOW_LOGTAG));

    logvalue = NSCam::Utils::Properties::property_get_int32(
        "vendor.drv.ccu.log.cculens", IGNORE_S);/*3*/
    *log_taglevel = (*log_taglevel & ~(CCU_LOG_MASK(CCU_LENS_LOGTAG))) |
        (logvalue << CCU_LOG_MASK_OFFSET(CCU_LENS_LOGTAG));

    logvalue = NSCam::Utils::Properties::property_get_int32(
        "vendor.drv.ccu.log.ccusensor", IGNORE_S);/*2*/
    *log_taglevel = (*log_taglevel & ~(CCU_LOG_MASK(CCU_SENSOR_LOGTAG))) |
        (logvalue << CCU_LOG_MASK_OFFSET(CCU_SENSOR_LOGTAG));

    logvalue = NSCam::Utils::Properties::property_get_int32(
        "vendor.drv.ccu.log.ccumust", PRINT_S);/*1*/
    *log_taglevel = (*log_taglevel & ~(CCU_LOG_MASK(CCU_MUST_LOGTAG))) |
        (logvalue << CCU_LOG_MASK_OFFSET(CCU_MUST_LOGTAG));

    logvalue = NSCam::Utils::Properties::property_get_int32(
        "vendor.drv.ccu.log.ccuflowbasic", IGNORE_S);/*0*/
    *log_taglevel = (*log_taglevel & ~(CCU_LOG_MASK(CCU_FLOW_BASIC_LOGTAG))) |
        (logvalue << CCU_LOG_MASK_OFFSET(CCU_FLOW_BASIC_LOGTAG));
    // notify : tag number cannot over 16 now use reserve first

    LOGM_INF_MUST(gCcuDrvObj.mUserModuleId, "log_control %d\n", *log_taglevel);

    logvalue = NSCam::Utils::Properties::property_get_int32(
        "vendor.drv.ccu.log", *log_taglevel);
    *log_taglevel = logvalue;
    LOGM_INF_MUST(gCcuDrvObj.mUserModuleId, "log_taglevel %x\n", *log_taglevel);
}
