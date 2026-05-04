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
/* MediaTek Inc. (C) 2020. All rights reserved.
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

#define LOG_TAG "imgstream-DaemonComm"

#include "hw/imgstream/src/main/1.0/ImgsysDaemonComm.h"

#include <dlfcn.h>
#include <errno.h>
#include <inttypes.h>

#include <sstream>
#include <string>

#include "hw/imgstream/src/main/1.0/imgsys_daemon.h"
#include "ImgstreamRequestTrack.h"
#include "ImgS-Compiler.h"
#include "ImgS-Dumpstate.h"
#include "ImgS-Logs.h"
#include "ImgS-LogTool.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Properties.h"
#include "ImgS-Trace.h"
#include "TimeGuard.h"

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOG4(...)  MY_LOGI_IF(gLogLevel >= 4, __VA_ARGS__)  // V
#define MY_LOG3(...)  MY_LOGI_IF(gLogLevel >= 3, __VA_ARGS__)  // D
#define MY_LOG2(...)  MY_LOGI_IF(gLogLevel >= 2, __VA_ARGS__)  // I
#define MY_LOG1(...)  MY_LOGI_IF(gLogLevel >= 1, __VA_ARGS__)  // W
#define MY_LOG0(...)  MY_LOGI_IF(gLogLevel >= 0, __VA_ARGS__)  // E


/******************************************************************************
 *
 ******************************************************************************/
static imgsys_daemon_module gDaemonOps;
static void*                gDaemonLib = NULL;
static int                  gLogLevel = 0;

/******************************************************************************
 *
 ******************************************************************************/
static void setupLoglevel() {
  const char* key = "persist.vendor.camera.imgstream.ImgsysDaemonComm.loglevel";
  int value = imgs_property_get_int32(key, 2);  // I-level
  MY_LOGI("%s=%d", key, value);
  gLogLevel = value;
}

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSImgStream {

/******************************************************************************
 *
 ******************************************************************************/
static int load(
    const char* symbol,
    const char* path,
    void*& handle,
    void*& address) {
  int status = -EINVAL;
  handle = dlopen(path, RTLD_NOW);
  if (cc_unlikely(handle == NULL)) {
    char const *err_str = dlerror();
    MY_LOGE("load: module=%s\n%s", path, err_str ? err_str : "unknown");
    status = -EINVAL;
    goto done;
  }

  address = dlsym(handle, symbol);
  if (cc_unlikely(address == NULL)) {
    MY_LOGE("load: couldn't find symbol %s", symbol);
    status = -EINVAL;
    goto done;
  }

  /* success */
  status = 0;

done:
  if (cc_unlikely(status != 0)) {
    address = NULL;
    if (handle != NULL) {
      int res = dlclose(handle);
      MY_LOGW_IF(res < 0, "dlclose");
      handle = NULL;
    }
  } else {
    MY_LOGI("loaded path=%s address=%p handle=%p", path, address, handle);
  }
  return status;
}

/******************************************************************************
 *
 ******************************************************************************/
static void showDaemon(const imgsys_daemon_module& o) {
  MY_LOGI("%s", toString(o).c_str());
}

static bool loadDaemon() {
  void* sym = NULL;
  int status = load(HAL_MODULE_INFO_SYM_AS_STR,
                    "libimgsys_daemon.so",
                    gDaemonLib, sym);
  if (cc_unlikely(status < 0 || !sym)) {
    memset(&gDaemonOps, 0, sizeof(gDaemonOps));
    return false;
  }

  gDaemonOps = *reinterpret_cast<imgsys_daemon_module*>(sym);

  showDaemon(gDaemonOps);

#define SANITY_SIZE(_struct_, _field_)                                        \
    MY_LOGF_IF(                                                               \
        sizeof(_struct_) != gDaemonOps._field_,                               \
        "size mismatch: "                                                     \
        "expected sizeof(" #_struct_ ") = %zu, "                              \
        "received " #_field_ " = %u",                                         \
        sizeof(_struct_), gDaemonOps._field_);

  SANITY_SIZE(imgsys_daemon_module, sizeof_struct);
  SANITY_SIZE(imgsys_daemon_descbuf, sizeof_descbuf);

  return true;
}

static void unloadDaemon() {
  if (cc_likely(gDaemonLib)) {
    int res = dlclose(gDaemonLib);
    MY_LOGW_IF(res < 0, "dlclose");
    gDaemonLib = NULL;
  }
  memset(&gDaemonOps, 0, sizeof(gDaemonOps));
}

/******************************************************************************
 *
 ******************************************************************************/
static void dumpImgStreamMgrInvokedByDaemon(const char* title, int where) {
  imgs_dumpstate(
  imgs_dumpstate_params{
    .title = title,
    .where = where,
    .backtrace = 0,
    .timeoutMS = -1,
  });
}

/******************************************************************************
 *
 ******************************************************************************/
ImgsysDaemonComm::ImgsysDaemonComm() {
  setupLoglevel();
  loadDaemon();
  if (auto f = gDaemonOps.set_debug_callback) {
    imgsys_daemon_debug_callback_t cbs = {
      .dump_state = dumpImgStreamMgrInvokedByDaemon,
      // FIXME: implicit and unclear
      .modify_timeout_procedure = timeguard_report_imgsys_aborting,
      .reserved = {0},
    };
    f(&cbs, sizeof(cbs));
    return;
  }
}

ImgsysDaemonComm::~ImgsysDaemonComm() {
  unloadDaemon();
}

/******************************************************************************
 *
 ******************************************************************************/
void ImgsysDaemonComm::registerBufferFd(int action, int fd) {
  IMGS_TRACE_NAME(D_FDMAP, "ImgsysDaemonComm::registerBufferFd");
  if (auto f = gDaemonOps.register_buf_fd) {
    imgsys_daemon_register_buf_fd_params_t params = {
      .action = action,
      .fd = fd,
    };
    f(&params);
    return;
  }
}

bool ImgsysDaemonComm::clearToken(uint64_t owner, uint64_t imgstm_ins) {
  IMGS_TRACE_NAME(I_INIT, "ImgsysDaemonComm::clearToken");
  if (auto f = gDaemonOps.clear_token) {
    MY_LOGK("call clear_token(%#" PRIx64 ", %#" PRIx64 ")", owner, imgstm_ins);
    f(owner, imgstm_ins);
    return true;
  }
  MY_LOGW("unsupported");
  return false;
}

void ImgsysDaemonComm::notifyTimeout() {
  IMGS_TRACE_NAME(D, "ImgsysDaemonComm::notifyTimeout");
  if (auto f = gDaemonOps.notify_timeout) {
    f();
    return;
  }
  MY_LOGW("unsupported");
}

void ImgsysDaemonComm::queueRequest(
    RequestInfo* requestInfo,
    VNDescBuf* pVNDescBuf) {
  IMGS_TRACE_NAME(D_ENQ, "ImgsysDaemonComm::queueRequest");

  if (cc_unlikely(!pVNDescBuf)) {
    MY_LOG3("pVNDescBuf==nullptr");
    return;
  }

  // Record the start timestamp
  auto debugInfo = requestInfo->request->getDebugInfo();
  if (cc_likely(debugInfo)) {
    getCurrentLogTime(debugInfo->
        ts[RequestDebugInfo::TS_ENQUE_REQUEST_TO_DAEMON_START]);
  }


  imgsys_daemon_descbuf descbuf = {
    .fd = pVNDescBuf->fd,
    .offset = pVNDescBuf->offset,
    .bufva = static_cast<uint64_t>(pVNDescBuf->bufva),
    .bufsize = static_cast<uint32_t>(pVNDescBuf->bufsize),
  };

  switch (requestInfo->memMode) {
  case MEMORY_MODE_NORMAL: {
      auto f = gDaemonOps.queue_request;
      if (cc_likely(f)) {
        MY_LOG3("queue_request(%s)", toString(descbuf).c_str());
        reqtrack::enqueToDaemon(requestInfo->pTrack);
        f(&descbuf);
      }
      break;
    }
  default: {
      auto f = gDaemonOps.queue_smvr_request;
      if (cc_likely(f)) {
        MY_LOG3("queue_smvr_request(%s)", toString(descbuf).c_str());
        reqtrack::enqueToDaemon(requestInfo->pTrack);
        f(&descbuf);
      }
      break;
    }
  }


  // Record the end timestamp
  if (cc_likely(debugInfo)) {
    getCurrentLogTime(debugInfo->
        ts[RequestDebugInfo::TS_ENQUE_REQUEST_TO_DAEMON_END]);
  }
}

};  // namespace NSImgStream
};  // namespace NSCam
