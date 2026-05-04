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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#ifndef HW_IMGSTREAM_INC_DRV_COMMON_REQUESTINFO_H_
#define HW_IMGSTREAM_INC_DRV_COMMON_REQUESTINFO_H_
//
#include <cstdint>
#include <functional>
#include <iomanip>
#include <ios>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include "mtkcam-core/hw/imgstream/IImgStreamDef.h"

#include "ImgS-LinuxTypes.h"
#include "ImgS-Properties.h"
#include "ImgS-swconfigs.h"
#include "SceneControl.h"


namespace NSCam {
namespace NSImgStream {
struct VNDescBuf {
  int       fd = -1;
  uint32_t  offset = 0;
  uint32_t  bufsize = 0;
  uint64_t  bufva = 0;
};
};  // namespace NSImgStream
};  // namespace NSCam

static inline std::string toString(const NSCam::NSImgStream::VNDescBuf& o) {
  std::ostringstream oss;
  oss << '{';
  oss << " .fd=" << o.fd;
  oss << " .offset=" << o.offset;
  oss << " .bufsize=" << o.bufsize;
  oss << " .bufva=" << std::hex << o.bufva;
  oss << " }";
  return oss.str();
}


namespace NSCam {
namespace NSImgStream {
struct CtrlMetaBuf {
  int       fd = -1;
  uint32_t  offset = 0;
  uint32_t  bufsize = 0;
  uint64_t  bufva = 0;
};
};  // namespace NSImgStream
};  // namespace NSCam

static inline std::string toString(const NSCam::NSImgStream::CtrlMetaBuf& o) {
  std::ostringstream oss;
  oss << '{';
  oss << " .fd=" << o.fd;
  oss << " .offset=" << o.offset;
  oss << " .bufsize=" << o.bufsize;
  oss << " .bufva=" << std::hex << o.bufva;
  oss << " }";
  return oss.str();
}


namespace NSCam {
namespace NSImgStream {
struct RequestInfo {
  //----------------------------------------------------------------------------
  // Setup at init stage

  EIGHTCC                   userId;
  uint32_t                  memMode = 0;
  std::function<void(RequestInfo*, int status)> handleRequestDone;
  std::shared_ptr<IRequest> request;


  //----------------------------------------------------------------------------
  // Setup at request stage

  /**
   * @var tid           The thread id to call ImgStream::enque().
   * @var tidPoll       [debug] The thread id to poll request done.
   * @var enqueTs_Mono  The enque timestamp via clock_gettime(CLOCK_MONOTONIC)
   * @var enque_time    The enque timestamp via gettimeofday
   * @var done          It indicates request done or not
   */
  int                       tid = 0;
  int                       tidPoll = 0;
  struct timespec           enqueTs_Mono;
  struct timeval            enque_time;
  bool                      done = false;
  uint64_t*                 pTrack = nullptr;
  std::list<VNDescBuf>      listVNDescBuf;
  std::list<CtrlMetaBuf>    listCtrlMetaBuf;
  const CtrlMetaBuf*        pCMBuf = nullptr;  // &listCtrlMetaBuf.front()
  std::shared_ptr<const NSCam::NSImgStream::ImgParams> pParams;
};
};  // namespace NSImgStream
};  // namespace NSCam

static inline std::string toString(const NSCam::NSImgStream::RequestInfo& o) {
  std::ostringstream oss;
  oss << "{"
      << " " << std::left << std::setw(8) << o.userId.c_str()
      << " .tid=" << o.tid << ',' << o.tidPoll;
  // oss << " .enqueTs_Mono=" << ::toString(o.enqueTs_Mono);
  oss << " .done=" << o.done;
  if (auto m = static_cast<uint32_t>(o.memMode)) {
    oss << " .memMode=" << m;
  }
  if (auto p = o.pTrack) {
    oss << " .track=" << std::hex << *p;
  }
  if (auto p = o.request) {
    oss << " .request=" << p->toString();
  }
  if (auto p = o.pParams) {
    oss << " .ImgParams=" << ::toString(*p);
  }
  oss << " }";
  return oss.str();
}

#endif  // HW_IMGSTREAM_INC_DRV_COMMON_REQUESTINFO_H_
