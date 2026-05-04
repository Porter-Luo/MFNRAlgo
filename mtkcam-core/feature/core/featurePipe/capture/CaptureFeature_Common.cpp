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
 * MediaTek Inc. (C) 2018. All rights reserved.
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

#include "featurePipe/capture/CaptureFeature_Common.h"
#include <camera_custom_nvram.h>
// Standard C header file
#include <dlfcn.h>
// Standard C++ header file
#include <algorithm>
#include <chrono>
#include <iomanip>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <vector>
// Module header file
#include "mtkcam-core/utils/SImager/ISImager.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
// eis
#include "hal/inc/camera_custom_eis.h"
#include "mtkcam-interfaces/feature/eis/EisInfo.h"
// nvram tuning
#include "mtkcam-core/nvram/INvBufUtil.h"
#if MTK_CAM_NEW_NVRAM_SUPPORT
#include "mtkcam-core/utils/mapping_mgr/cam_idx_mgr.h"
#endif
//
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
//
#include "featurePipe/core/include/DebugUtil.h"
//
// isp tuning
#include "isp_tuning/isp_tuning.h"
// stereo
#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h"
// Local header file
#include "CaptureFeatureRequest.h"
// Logging

#define PIPE_MODULE_TAG "MtkCam/CapturePipe"
#define PIPE_CLASS_TAG "Util"
#define PIPE_TRACE TRACE_CAPTURE_FEATURE_COMMON
#include "featurePipe/core/include/PipeLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_FPIPE);

#define ENABLE_DUAL_FOV_CROP MTRUE

/*******************************************************************************
 * MACRO Utilities Define.
 ********************************************************************************/
namespace {  // anonymous namespace for MACRO function

using AutoObject =
    NSCam::NSCamFeature::NSFeaturePipe::NSCapture::UniquePtr<const char>;
//
auto createAutoScoper(const char* funcName) -> AutoObject {
  MY_LOGD("[%s] +", funcName);
  return AutoObject(funcName, [](const char* p) { MY_LOGD("[%s] -", p); });
}
#define SCOPED_TRACER() auto scoped_tracer = ::createAutoScoper(__FUNCTION__)
//
//
template <typename T, typename... Ts>
auto createAutoTimer(T funcName, T fmt, Ts... args) -> AutoObject {
  static const MINT32 LENGTH = 512;
  using Timing = std::chrono::time_point<std::chrono::high_resolution_clock>;
  using DuationTime = std::chrono::duration<float, std::milli>;
  //
  char* pBuf = new char[LENGTH];

  if (snprintf(pBuf, LENGTH, fmt, args...) < 0) {
    MY_LOGW("create AutoTimer fails");
    return nullptr;
  }
  //
  Timing startTime = std::chrono::high_resolution_clock::now();
  return AutoObject(pBuf, [funcName, startTime](const char* p) {
    Timing endTime = std::chrono::high_resolution_clock::now();
    DuationTime duationTime = endTime - startTime;
    MY_LOGD("[%s] %s, elapsed(ms):%.4f", funcName, p, duationTime.count());
    delete[] p;
  });
}
#define AUTO_TIMER(FMT, arg...) \
  auto auto_timer = ::createAutoTimer(__FUNCTION__, FMT, ##arg);
//
#define UNREFERENCED_PARAMETER(param) (param)
//
}  // anonymous namespace

/*******************************************************************************
 * Namespace start.
 ********************************************************************************/
namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

/*******************************************************************************
 * Alias.
 ********************************************************************************/
using NSImgStream::IImgStream;
//
using NSImgStream::CropInfo;
using NSImgStream::FrameParams;
using NSImgStream::ImgExtraParam;
using NSImgStream::ImgParams;
using NSImgStream::PortInfo;
using NSImgStream::IMG_PORT;
using NSImgStream::PortCaps;
//
using NSImgStream::IMG_DIP_HW_VERSION_6S;
using NSImgStream::IMG_SYS_INFO_DIPVERSION;

/*******************************************************************************
 * Global Function.
 *******************************************************************************/

template <typename T, typename... Ts>
MBOOL dumpToFile(mcam::IImageBuffer* buffer, T fmt, Ts... args);

MUINT32 align(MUINT32 val, MUINT32 bits);

MUINT getSensorRawFmt(MINT32 sensorId);

/*******************************************************************************
 * Class Define
 *******************************************************************************/
/**
 * @brief buffer resizer implementation
 */
class BufResizer final : public IHolder {
 public:
  BufResizer(mcam::IImageBuffer* pBuf, const MSize& size) : mpBuf(pBuf) {
    mOriSize = mpBuf->getImgSize();
    mpBuf->setExtParam(size);
    MY_LOGD("ctor:%p change output image size from (%d, %d) to (%d, %d)", this,
            mOriSize.w, mOriSize.h, mpBuf->getImgSize().w,
            mpBuf->getImgSize().h);
  }

  ~BufResizer() { MY_LOGD("dtor:%p", this); }

 private:
  mcam::IImageBuffer* mpBuf = NULL;
  MSize mOriSize = MSize(0, 0);
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// Global Function Implementation.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MBOOL
formatConverter(MINT32 sensorIdx,
                const mcam::IImageBuffer* pSrcImg,
                mcam::IImageBuffer* pDstImg) {
  SCOPED_TRACER();

  AUTO_TIMER(
      "format transfer, srcSize:%dx%d, srcFmt:%s, dstSize:%dx%d, dstFmt:%s",
      pSrcImg->getImgSize().w, pSrcImg->getImgSize().h,
      ImgFmt2Name(pSrcImg->getImgFormat()), pDstImg->getImgSize().w,
      pDstImg->getImgSize().h, ImgFmt2Name(pDstImg->getImgFormat()));

  using NSSImager::ISImager;
  auto pSImager = UniquePtr<ISImager>(
      ISImager::createInstance(pSrcImg, sensorIdx), [](ISImager* p) {
        if (p != nullptr)
          p->destroyInstance();
      });

  if (pSImager == nullptr) {
    MY_LOGE("ISImager::createInstance() failed!!!");
    return MFALSE;
  }

  if (!pSImager->setTargetImgBuffer(pDstImg)) {
    MY_LOGE("setTargetImgBuffer failed!!!");
    return MFALSE;
  }
  if (!pSImager->execute()) {
    MY_LOGE("execute failed!!!");
    return MFALSE;
  }

  return MTRUE;
}

template <typename T, typename... Ts>
MBOOL dumpToFile(mcam::IImageBuffer* buffer, T fmt, Ts... args) {
  MBOOL ret = MFALSE;
  if (buffer && fmt) {
    char filename[256];

    if (snprintf(filename, sizeof(filename), fmt, args...) < 0) {
      MY_LOGW("create filename fails");
      return MFALSE;
    }
    buffer->saveToFile(filename);
    ret = MTRUE;
  }
  return ret;
}

MUINT32
align(MUINT32 val, MUINT32 bits) {
  // example: align 5 bits => align 32
  MUINT32 mask = (0x01 << bits) - 1;
  return (val + mask) & (~mask);
}

MUINT
getSensorRawFmt(MINT32 sensorId) {
  MUINT ret = SENSOR_RAW_FMT_NONE;
  IHalSensorList* sensorList = IHalSensorList::get();
  if (NULL == sensorList) {
    MY_LOGE("cannot get sensor list");
    return ret;
  }

  if (!sensorList->isPhysicalDevice(sensorId)) {
    MY_LOGW("Device(%d) is not a physical device!", sensorId);
    return ret;
  }

  SensorStaticInfo sensorStaticInfo;
  memset(&sensorStaticInfo, 0, sizeof(SensorStaticInfo));
  MINT32 sendorDevIndex = sensorList->querySensorDevIdx(sensorId);
  sensorList->querySensorStaticInfo(sendorDevIndex, &sensorStaticInfo);

  ret = sensorStaticInfo.rawFmtType;
  MY_LOGD("get sensor raw Fmt, sensorId:%d, sendorIndex:%d, rawFmt:%u",
          sensorId, sendorDevIndex, ret);
  return ret;
}

bool
getSensorOutputNCell(int32_t const sensorId,
                     uint32_t const sensorMode) {
  IHalSensorList* sensorList = IHalSensorList::get();
  if (NULL == sensorList) {
    MY_LOGE("cannot get sensor list");
    return false;
  }

  NSCam::SensorStaticInfo sensorStaticInfo;
  memset(&sensorStaticInfo, 0, sizeof(SensorStaticInfo));
  MINT32 sensorDevIndex = sensorList->querySensorDevIdx(sensorId);
  sensorList->querySensorStaticInfo(sensorDevIndex, &sensorStaticInfo);
  // no need to check cell type for sw rm sensor
  if (sensorStaticInfo.rawFmtType == SENSOR_RAW_4CELL) {
    return false;
  }
  uint32_t u4RawFmtType = sensorStaticInfo.mode_stats[sensorMode].rawFmtType;
  MY_LOGD("sensorId(%d), scene(%d), rawFmtType(%d)",
           sensorId, sensorMode, u4RawFmtType);

  return (u4RawFmtType == SENSOR_RAW_4CELL);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Global Function and Variable Implementation.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
static const NodeID_T sPathMap[NUM_OF_PATH][2] = {
    {NID_ROOT, NID_ROOT},             // PID_ENQUE
    {NID_ROOT, NID_CUSTOM},           // PID_ROOT_TO_CUSTOM
    {NID_ROOT, NID_RAW},              // PID_ROOT_TO_RAW
    {NID_ROOT, NID_P2A},              // PID_ROOT_TO_P2A
    {NID_ROOT, NID_P2B},              // PID_ROOT_TO_P2B
    {NID_ROOT, NID_MULTIRAW},         // PID_ROOT_TO_MULTIRAW
    {NID_ROOT, NID_YUV},              // PID_ROOT_TO_YUV
    {NID_RAW, NID_P2A},               // PID_RAW_TO_P2A
    {NID_MULTIRAW, NID_P2A},          // PID_MULTIRAW_TO_P2A
    {NID_P2A, NID_DEPTH},             // PID_P2A_TO_DEPTH
    {NID_P2A, NID_FUSION_VSDOF},      // PID_P2A_TO_FUSION_V
    {NID_P2A, NID_FUSION_ZOOM},       // PID_P2A_TO_FUSION_Z
    {NID_P2A, NID_MULTIYUV},          // PID_P2A_TO_MULTIYUV
    {NID_P2A, NID_YUV},               // PID_P2A_TO_YUV
    {NID_P2A, NID_YUV2},              // PID_P2A_TO_YUV2
    {NID_P2A, NID_MDP},               // PID_P2A_TO_MDP
    {NID_P2A, NID_FD},                // PID_P2A_TO_FD
    {NID_P2B, NID_YUV},               // PID_P2B_TO_YUV
    {NID_P2B, NID_P2A},               // PID_P2B_TO_P2A
    {NID_FD, NID_DEPTH},              // PID_FD_TO_DEPTH
    {NID_FD, NID_FUSION_VSDOF},       // PID_FD_TO_FUSION_V
    {NID_FD, NID_FUSION_ZOOM},        // PID_FD_TO_FUSION_Z
    {NID_FD, NID_MULTIYUV},           // PID_FD_TO_MULTIFRAME
    {NID_FD, NID_YUV},                // PID_FD_TO_YUV
    {NID_FD, NID_YUV2},               // PID_FD_TO_YUV2
    {NID_MULTIYUV, NID_YUV},          // PID_MULTIFRAME_TO_YUV
    {NID_MULTIYUV, NID_YUV2},         // PID_MULTIFRAME_TO_YUV2
    {NID_MULTIYUV, NID_FUSION_ZOOM},  // PID_MULTIFRAME_TO_FUSION_Z
    {NID_MULTIYUV, NID_MDP_C},        // PID_MULTIFRAME_TO_MDP_C
    {NID_MULTIYUV, NID_BOKEH},        // PID_MULTIFRAME_TO_BOKEH
    {NID_MULTIYUV, NID_MDP},          // PID_MULTIFRAME_TO_MDP
    {NID_FUSION_VSDOF, NID_YUV},      // PID_FUSION_V_TO_YUV
    {NID_FUSION_VSDOF, NID_YUV2},     // PID_FUSION_V_TO_YUV2
    {NID_FUSION_VSDOF, NID_MDP},      // PID_FUSION_V_TO_MDP
    {NID_DEPTH, NID_BOKEH},           // PID_DEPTH_TO_BOKEH
    {NID_DEPTH, NID_YUV2},            // PID_DEPTH_TO_YUV2
    {NID_YUV, NID_MDP_C},             // PID_YUV_TO_MDP_C
    {NID_YUV, NID_BOKEH},             // PID_YUV_TO_BOKEH
    {NID_YUV, NID_FUSION_ZOOM},       // PID_YUV_TO_FUSION_Z
    {NID_YUV, NID_YUV2},              // PID_YUV_TO_YUV2
    {NID_YUV, NID_MDP},               // PID_YUV_TO_MDP
    {NID_FUSION_ZOOM, NID_YUV2},      // PID_FUSION_Z_YUV2
    {NID_FUSION_ZOOM, NID_MDP},       // PID_FUSION_Z_MDP
    {NID_BOKEH, NID_MDP_B},           // PID_BOKEH_TO_MDP_B
    {NID_BOKEH, NID_YUV2},            // PID_BOKEH_TO_YUV2
    {NID_BOKEH, NID_MDP},             // PID_BOKEH_TO_MDP
    {NID_YUV2, NID_MDP},              // PID_YUV2_TO_MDP
};

const char* PathID2Name(PathID_T pid) {
  switch (pid) {
    case PID_ENQUE:
      return "enque";
    case PID_ROOT_TO_CUSTOM:
      return "root_to_custom";
    case PID_ROOT_TO_RAW:
      return "root_to_raw";
    case PID_ROOT_TO_P2A:
      return "root_to_p2a";
    case PID_ROOT_TO_P2B:
      return "root_to_p2b";
    case PID_ROOT_TO_MULTIRAW:
      return "root_to_multiraw";
    case PID_ROOT_TO_YUV:
      return "root_to_yuv";
    case PID_RAW_TO_P2A:
      return "raw_to_p2a";
    case PID_MULTIRAW_TO_P2A:
      return "multiraw_to_p2a";
    case PID_P2A_TO_DEPTH:
      return "p2a_to_depth";
    case PID_P2A_TO_FUSION_V:
      return "p2a_to_fusion_vsdof";
    case PID_P2A_TO_FUSION_Z:
      return "p2a_to_fusion_zoom";
    case PID_P2A_TO_MULTIYUV:
      return "p2a_to_multiyuv";
    case PID_P2A_TO_YUV:
      return "p2a_to_yuv";
    case PID_P2A_TO_YUV2:
      return "p2a_to_yuv2";
    case PID_P2A_TO_MDP:
      return "p2a_to_mdp";
    case PID_P2A_TO_FD:
      return "p2a_to_fd";
    case PID_P2B_TO_YUV:
      return "p2b_to_yuv";
    case PID_P2B_TO_P2A:
      return "p2b_to_p2a";
    case PID_FD_TO_DEPTH:
      return "fd_to_depth";
    case PID_FD_TO_FUSION_V:
      return "fd_to_fusion_vsdof";
    case PID_FD_TO_FUSION_Z:
      return "fd_to_zoom_vsdof";
    case PID_FD_TO_MULTIFRAME:
      return "fd_to_multiframe";
    case PID_FD_TO_YUV:
      return "fd_to_yuv";
    case PID_FD_TO_YUV2:
      return "fd_to_yuv2";
    case PID_MULTIFRAME_TO_YUV:
      return "multiframe_to_yuv";
    case PID_MULTIFRAME_TO_YUV2:
      return "multiframe_to_yuv2";
    case PID_MULTIFRAME_TO_FUSION_Z:
      return "multiframe_to_fusion_zoom";
    case PID_MULTIFRAME_TO_MDP_C:
      return "multiframe_to_mdpc";
    case PID_MULTIFRAME_TO_BOKEH:
      return "multiframe_to_bokeh";
    case PID_MULTIFRAME_TO_MDP:
      return "multiframe_to_mdp";
    case PID_FUSION_V_TO_YUV:
      return "fusion_vsdof_to_yuv";
    case PID_FUSION_V_TO_YUV2:
      return "fusion_vsdof_to_yuv2";
    case PID_FUSION_V_TO_MDP:
      return "fusion_vsdof_to_mdp";
    case PID_DEPTH_TO_BOKEH:
      return "depth_to_bokeh";
    case PID_DEPTH_TO_YUV2:
      return "depth_to_yuv2";
    case PID_YUV_TO_MDP_C:
      return "yuv_to_mdpc";
    case PID_YUV_TO_BOKEH:
      return "yuv_to_bokeh";
    case PID_YUV_TO_FUSION_Z:
      return "yuv_to_fusion_zoom";
    case PID_YUV_TO_YUV2:
      return "yuv_to_yuv2";
    case PID_YUV_TO_MDP:
      return "yuv_to_mdp";
    case PID_FUSION_Z_TO_YUV2:
      return "fusion_zoom_to_yuv2";
    case PID_FUSION_Z_TO_MDP:
      return "fusion_zoom_to_mdp";
    case PID_BOKEH_TO_MDP_B:
      return "bokeh_to_mdpb";
    case PID_BOKEH_TO_YUV2:
      return "bokeh_to_yuv2";
    case PID_BOKEH_TO_MDP:
      return "bokeh_to_mdp";
    case PID_YUV2_TO_MDP:
      return "yuv2_to_mdp";
    case PID_DEQUE:
      return "deque";

    default:
      return "unknown";
  }
}

const char* NodeID2Name(NodeID_T nid) {
  switch (nid) {
    case NID_ROOT:
      return "root";
    case NID_CUSTOM:
      return "custom";
    case NID_RAW:
      return "raw";
    case NID_MULTIRAW:
      return "multiraw";
    case NID_P2A:
      return "p2a";
    case NID_P2B:
      return "p2b";
    case NID_FD:
      return "fd";
    case NID_MULTIYUV:
      return "multiyuv";
    case NID_FUSION_VSDOF:
      return "fusion_vsdof";
    case NID_FUSION_ZOOM:
      return "fusion_zoom";
    case NID_DEPTH:
      return "depth";
    case NID_YUV:
      return "yuv";
    case NID_YUV_R1:
      return "yuv_r1";
    case NID_YUV_R2:
      return "yuv_r2";
    case NID_YUV_R3:
      return "yuv_r3";
    case NID_YUV_R4:
      return "yuv_r4";
    case NID_YUV_R5:
      return "yuv_r5";
    case NID_YUV2:
      return "yuv2";
    case NID_YUV2_R1:
      return "yuv2_r1";
    case NID_YUV2_R2:
      return "yuv2_r2";
    case NID_YUV2_R3:
      return "yuv2_r3";
    case NID_YUV2_R4:
      return "yuv2_r4";
    case NID_YUV2_R5:
      return "yuv2_r5";
    case NID_BOKEH:
      return "bokeh";
    case NID_MDP:
      return "mdp";
    case NID_MDP_B:
      return "mdp_b";
    case NID_MDP_C:
      return "mdp_c";

    default:
      return "unknown";
  }
}

const char* TypeID2Name(TypeID_T tid) {
  switch (tid) {
    case TID_MAN_FULL_RAW:
      return "man_full_raw";
    case TID_MAN_FULL_RAW_ME:
      return "man_full_raw_me";
    case TID_MAN_FULL_RAW_SE:
      return "man_full_raw_se";
    case TID_MAN_FULL_YUV:
      return "man_full_yuv";
    case TID_MAN_FULL_YUV_ME:
      return "man_full_yuv_me";
    case TID_MAN_FULL_YUV_SE:
      return "man_full_yuv_se";
    case TID_MAN_FULL_PURE_YUV:
      return "man_full_pure_yuv";
    case TID_MAN_CAMSV_QBIN_RAW:
      return "man_camsv_qbin_raw";
    case TID_MAN_RSZ_RAW:
      return "man_rsz_raw";
    case TID_MAN_RSZ_YUV:
      return "man_rsz_yuv";
    case TID_MAN_CAP_YUV:
      return "man_cap_yuv";
    case TID_MAN_CROP1_YUV:
      return "man_crop1_yuv";
    case TID_MAN_CROP2_YUV:
      return "man_crop2_yuv";
    case TID_MAN_CROP3_YUV:
      return "man_crop3_yuv";
    case TID_MAN_SPEC_YUV:
      return "man_spec_yuv";
    case TID_MAN_DEPTH:
      return "man_depth";
    case TID_MAN_TNCS:
      return "man_tncs";
    case TID_MAN_FD_YUV:
      return "man_fd_yuv";
    case TID_MAN_FD:
      return "man_fd";
    case TID_SUB_FULL_RAW:
      return "sub_full_raw";
    case TID_SUB_FULL_RAW_ME:
      return "sub_full_raw_me";
    case TID_SUB_FULL_RAW_SE:
      return "sub_full_raw_se";
    case TID_SUB_FULL_YUV:
      return "sub_full_yuv";
    case TID_SUB_RSZ_RAW:
      return "sub_rsz_raw";
    case TID_SUB_RSZ_YUV:
      return "sub_rsz_yuv";
    case TID_SUB_CAP_YUV:
      return "sub_cap_yuv";
    case TID_POSTVIEW:
      return "postview";
    case TID_JPEG:
      return "jpeg";
    case TID_THUMBNAIL:
      return "thumbnail";
    case TID_AISEG_MAP_YUV:
      return "aiseg_map_yuv";
    case TID_ENC_JPEG:
      return "enc_jpeg";
    case TID_MAN_CLEAN:
      return "clean";
    case TID_MAN_BOKEH:
      return "bokeh";

    case NULL_TYPE:
      return "";

    default:
      return "unknown";
  }
}

const char* FeatID2Name(FeatureID_T fid) {
  switch (fid) {
    case FID_REMOSAIC:
      return "remosaic";
    case FID_ABF:
      return "abf";
    case FID_NR:
      return "nr";
    case FID_AINR:
      return "ainr";
    case FID_MFNR:
      return "mfnr";
    case FID_FB:
      return "fb";
    case FID_HDR:
      return "hdr";
    case FID_DEPTH:
      return "depth";
    case FID_BOKEH:
      return "bokeh";
    case FID_FUSION:
      return "fusion_vsdof";
    case FID_FUSION_ZOOM:
      return "fusion_zoom";
    case FID_CZ:
      return "cz";
    case FID_DRE:
      return "dre";
    case FID_HFG:
      return "hfg";
    case FID_DCE:
      return "dce";
    case FID_DSDN:
      return "dsdn";
    case FID_FB_3RD_PARTY:
      return "fb_3rd_party";
    case FID_HDR_3RD_PARTY:
      return "hdr_3rd_party";
    case FID_HDR2_3RD_PARTY:
      return "hdr2_3rd_party";
    case FID_MFNR_3RD_PARTY:
      return "mfnr_3rd_party";
    case FID_BOKEH_3RD_PARTY:
      return "bokeh_3rd_party";
    case FID_DEPTH_3RD_PARTY:
      return "depth_3rd_party";
    case FID_FUSION_3RD_PARTY:
      return "fusion_3rd_party";
    case FID_PUREBOKEH_3RD_PARTY:
      return "purebokeh_3rd_party";
    case FID_FUSION_ZOOM_3RD_PARTY:
      return "fusion_zoom_3rd_party";
    case FID_RELIGHTING_3RD_PARTY:
      return "relighting_3rd_party";
    case FID_AIHDR:
      return "aihdr";
    case FID_ZSDHDR_3RD_PARTY:
      return "zsdhdr_3rd_party";
    case FID_AISHUTTER2:
      return "aishutter2";

    default:
      return "unknown";
  }
}

const char* SizeID2Name(MUINT8 sizeId) {
  switch (sizeId) {
    case SID_FULL:
      return "full";
    case SID_RESIZED:
      return "resized";
    case SID_QUARTER:
      return "quarter";
    case SID_ARBITRARY:
      return "arbitrary";
    case SID_SPECIFIED:
      return "specified";
    case NULL_SIZE:
      return "";

    default:
      return "unknown";
  }
}

PathID_T FindPath(NodeID_T src, NodeID_T dst) {
  for (PathID_T pid = PID_ENQUE + 1; pid < NUM_OF_PATH; pid++) {
    if (sPathMap[pid][0] == src && sPathMap[pid][1] == dst) {
      return pid;
    }
  }
  return NULL_PATH;
}

MBOOL GetPath(PathID_T pid, NodeID_T& src, NodeID_T& dst) {
  if (pid >= NUM_OF_PATH)
    return MFALSE;

  src = sPathMap[pid][0];
  dst = sPathMap[pid][1];

  return MTRUE;
}

// TODO(MTK): new tuning setting?

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  CropCalculator Implementation.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
CropCalculator::CropCalculator(const std::vector<MINT32>& sensorList,
                               const CameraInfoMapT& cameraInfoMap,
                               MUINT32 uLogLevel,
                               MUINT32 uDualMode)
    : mLogLevel(uLogLevel), mDualMode(uDualMode) {
  for (size_t i = 0; i < sensorList.size(); i++) {
    std::shared_ptr<Transformer> pTrans = std::make_shared<Transformer>();
    auto iter = cameraInfoMap.find(sensorList[i]);
    if (iter != cameraInfoMap.end()) {
      pTrans->mActiveArray.p.x = iter->second.activeArray[0];
      pTrans->mActiveArray.p.y = iter->second.activeArray[1];
      pTrans->mActiveArray.s.w = iter->second.activeArray[2];
      pTrans->mActiveArray.s.h = iter->second.activeArray[3];
      MY_LOGD("Active Array(%d,%d)(%dx%d)", pTrans->mActiveArray.p.x,
              pTrans->mActiveArray.p.y, pTrans->mActiveArray.s.w,
              pTrans->mActiveArray.s.h);
      mTransformers[sensorList[i]] = pTrans;
    } else {
      MY_LOGD("no metadata provider, sensor:%d", sensorList[i]);
    }
  }
}

std::shared_ptr<CropCalculator::Factor> CropCalculator::getFactor(
    const IMetadata* pInAppMeta,
    const IMetadata* pInHalMeta,
    const MINT32 sensorId) {
  std::shared_ptr<Factor> pFactor = std::make_shared<Factor>();
  Factor& rFactor = *pFactor.get();
  std::shared_ptr<Transformer> pTrans = mTransformers[sensorId];

  if (!tryGetMetadata<MSize>(pInHalMeta, MTK_HAL_REQUEST_SENSOR_SIZE,
                             rFactor.mSensorSize)) {
    MY_LOGE("cannot get MTK_HAL_REQUEST_SENSOR_SIZE");
    return NULL;
  }

  const MSize& sensor = rFactor.mSensorSize;

  // 1. Get current p1 buffer crop status
  if (!(tryGetMetadata<MRect>(pInHalMeta, MTK_P1NODE_SCALAR_CROP_REGION,
                              rFactor.mP1SensorCrop) &&
        tryGetMetadata<MSize>(pInHalMeta, MTK_P1NODE_RESIZER_SIZE,
                              rFactor.mP1ResizerSize) &&
        tryGetMetadata<MRect>(pInHalMeta, MTK_P1NODE_DMA_CROP_REGION,
                              rFactor.mP1DmaCrop))) {
    MY_LOGW_IF(mLogLevel, "[FIXME] should sync with p1 for rFactor setting");
    rFactor.mP1SensorCrop = MRect(MPoint(0, 0), sensor);
    rFactor.mP1ResizerSize = sensor;
    rFactor.mP1DmaCrop = MRect(MPoint(0, 0), sensor);
  }

  // 2. Get sensor mode
  if (!tryGetMetadata<MINT32>(pInHalMeta, MTK_P1NODE_SENSOR_MODE,
                              rFactor.mSensorMode)) {
    MY_LOGE("cannot get MTK_P1NODE_SENSOR_MODE");
    return NULL;
  }

  // 3. Query crop region (in active array domain)
  // check which sensor is used
  MRect& cropRegion = rFactor.mActiveCrop;
  MRect& cropRegionTG = rFactor.mSensorCrop;
  if (!tryGetMetadata<MRect>(pInAppMeta, MTK_SCALER_CROP_REGION, cropRegion)) {
    cropRegion.p = MPoint(0, 0);
    cropRegion.s = pTrans->mActiveArray.s;
    rFactor.mbExistActiveCrop = MFALSE;
    MY_LOGW("no MTK_SCALER_CROP_REGION: using full crop size %dx%d",
            cropRegion.s.w, cropRegion.s.h);
  }
  if (!tryGetMetadata<MRect>(pInHalMeta, MTK_DUALZOOM_CAP_CROP, cropRegionTG)) {
    MY_LOGD("cannot get MTK_DUALZOOM_CAP_CROP, try sensor scaler crop region");
    MRectF cropRegionTGFloat(0.0f, 0.0f);
    if (IMetadata::getEntry<MFLOAT>(pInHalMeta, MTK_SENSOR_SCALER_CROP_REGION,
          cropRegionTGFloat.p.x, 0) == true &&
        IMetadata::getEntry<MFLOAT>(pInHalMeta, MTK_SENSOR_SCALER_CROP_REGION,
          cropRegionTGFloat.p.y, 1) == true &&
        IMetadata::getEntry<MFLOAT>(pInHalMeta, MTK_SENSOR_SCALER_CROP_REGION,
          cropRegionTGFloat.s.w, 2) == true &&
        IMetadata::getEntry<MFLOAT>(pInHalMeta, MTK_SENSOR_SCALER_CROP_REGION,
          cropRegionTGFloat.s.h, 3) == true) {
      MY_LOGD("use Hal meta TG crop from sensor scaler crop");
      cropRegionTG = cropRegionTGFloat.toMRect();
      rFactor.mHasTGCrop = MTRUE;
    } else {
      MY_LOGD("cannot get MTK_SENSOR_SCALER_CROP_REGION, using active crop");
      rFactor.mHasTGCrop = MFALSE;
    }
  } else {
    MY_LOGD("use Hal meta TG crop from dualzoom cap crop");
    rFactor.mHasTGCrop = MTRUE;
  }

  // 4. Query EIS Mode
  MUINT8 eisMode = MTK_CONTROL_VIDEO_STABILIZATION_MODE_OFF;
  MINT32 advEisMode = MTK_EIS_FEATURE_EIS_MODE_OFF;
  if (!tryGetMetadata<MUINT8>(pInAppMeta, MTK_CONTROL_VIDEO_STABILIZATION_MODE,
                              eisMode)) {
    MY_LOGW_IF(mLogLevel, "no MTK_CONTROL_VIDEO_STABILIZATION_MODE");
  }
  if (!tryGetMetadata<MINT32>(pInAppMeta, MTK_EIS_FEATURE_EIS_MODE,
                              advEisMode)) {
    MY_LOGW_IF(mLogLevel, "no MTK_EIS_FEATURE_EIS_MODE");
  }

  rFactor.mEnableEis = (eisMode == MTK_CONTROL_VIDEO_STABILIZATION_MODE_ON ||
                        advEisMode == MTK_EIS_FEATURE_EIS_MODE_ON);

  {  // enlarge mutex scope to avoid racing
    // 5. Use last rFactor if equal
    std::lock_guard<std::mutex> _l(pTrans->mLock);
    if (pTrans->mpLastFactor != NULL &&
        pTrans->mpLastFactor->isEqual(pFactor)) {
      return pTrans->mpLastFactor;
    } else {
      pTrans->mpLastFactor = pFactor;
    }

    // 6. Transform Matrix
    NSCamHW::HwTransHelper hwTransHelper(sensorId);
    if (!hwTransHelper.getMatrixToActive(rFactor.mSensorMode,
                                         rFactor.mSensor2Active) ||
        !hwTransHelper.getMatrixFromActive(rFactor.mSensorMode,
                                           rFactor.mActive2Sensor)) {
      MY_LOGE("fail to get HW transform matrix!");
      return NULL;
    }

    rFactor.mSensor2Resizer =
        simpleTransform(rFactor.mP1SensorCrop.p, rFactor.mP1SensorCrop.s,
                        rFactor.mP1ResizerSize);

    MRect& cropP2Region = rFactor.mP2RegionCrop;
    if (!tryGetMetadata<MRect>(pInHalMeta, MTK_P2NODE_CROP_REGION,
                               cropP2Region)) {
      cropP2Region.p = MPoint(0, 0);
      cropP2Region.s = MSize(0, 0);
    }

    if (!rFactor.mHasTGCrop) {
      rFactor.mActive2Sensor.transform(rFactor.mActiveCrop,
                                       rFactor.mSensorCrop);

      MY_LOGD(
          "Active:(%d,%d)(%dx%d) TG:(%d,%d)(%dx%d) Sensor:(%d,%d)(%dx%d) "
          "Resizer:(%dx%d) DMA:(%d,%d)(%dx%d) ValidRegion:(%d,%d)(%dx%d) "
          "SensorMode:(%d)",
          rFactor.mActiveCrop.p.x, rFactor.mActiveCrop.p.y,
          rFactor.mActiveCrop.s.w, rFactor.mActiveCrop.s.h,
          rFactor.mSensorCrop.p.x, rFactor.mSensorCrop.p.y,
          rFactor.mSensorCrop.s.w, rFactor.mSensorCrop.s.h,
          rFactor.mP1SensorCrop.p.x, rFactor.mP1SensorCrop.p.y,
          rFactor.mP1SensorCrop.s.w, rFactor.mP1SensorCrop.s.h,
          rFactor.mP1ResizerSize.w, rFactor.mP1ResizerSize.h,
          rFactor.mP1DmaCrop.p.x, rFactor.mP1DmaCrop.p.y,
          rFactor.mP1DmaCrop.s.w, rFactor.mP1DmaCrop.s.h,
          rFactor.mP2RegionCrop.p.x, rFactor.mP2RegionCrop.p.y,
          rFactor.mP2RegionCrop.s.w, rFactor.mP2RegionCrop.s.h,
          rFactor.mSensorMode);
    } else {
      MY_LOGD(
          "TG:(%d,%d)(%dx%d) Sensor:(%d,%d)(%dx%d) Resizer:(%dx%d) "
          "DMA:(%d,%d)(%dx%d) ValidRegion:(%d,%d)(%dx%d) SensorMode:(%d)",
          rFactor.mSensorCrop.p.x, rFactor.mSensorCrop.p.y,
          rFactor.mSensorCrop.s.w, rFactor.mSensorCrop.s.h,
          rFactor.mP1SensorCrop.p.x, rFactor.mP1SensorCrop.p.y,
          rFactor.mP1SensorCrop.s.w, rFactor.mP1SensorCrop.s.h,
          rFactor.mP1ResizerSize.w, rFactor.mP1ResizerSize.h,
          rFactor.mP1DmaCrop.p.x, rFactor.mP1DmaCrop.p.y,
          rFactor.mP1DmaCrop.s.w, rFactor.mP1DmaCrop.s.h,
          rFactor.mP2RegionCrop.p.x, rFactor.mP2RegionCrop.p.y,
          rFactor.mP2RegionCrop.s.w, rFactor.mP2RegionCrop.s.h,
          rFactor.mSensorMode);
    }

    // 7. Query EIS
    {
      // EIS Info
      MINT64 iEisInfo = 0;
      MUINT32 uEisFactor = 0;
      MUINT32 uEisMode = 0;
      if (rFactor.mEnableEis) {
        if (!tryGetMetadata<MINT64>(pInHalMeta, MTK_EIS_INFO, iEisInfo)) {
          rFactor.mEnableEis = MFALSE;
          MY_LOGD("cannot get MTK_EIS_INFO, current EIS_INFO = %" PRIi64 " ",
                  iEisInfo);
        } else {
          uEisFactor = EIS::EisInfo::getFactor(iEisInfo);
          uEisMode = EIS::EisInfo::getMode(iEisInfo);
          cropRegion.p.x +=
              (cropRegion.s.w * (uEisFactor - 100) / 2 / uEisFactor);
          cropRegion.p.y +=
              (cropRegion.s.h * (uEisFactor - 100) / 2 / uEisFactor);
          cropRegion.s = cropRegion.s * 100 / uEisFactor;
          MY_LOGD_IF(mLogLevel,
                     "EIS: Factor %d, Mode 0x%x , Crop Region(%d, %d, %dx%d)",
                     uEisFactor, uEisMode, cropRegion.p.x, cropRegion.p.y,
                     cropRegion.s.w, cropRegion.s.h);
        }
      }

      // EIS Region
      eis_region eisRegion;
      if (rFactor.mEnableEis && queryEisRegion(pInHalMeta, eisRegion)) {
        // calculate mv
        vector_f& rSensorMv = rFactor.mSensorEisMv;
        vector_f& rResizerMv = rFactor.mResizerEisMv;
        MBOOL isResizedDomain = MTRUE;

#if SUPPORT_EIS_MV
        if (eisRegion.is_from_zzr) {
          rResizerMv.p.x = eisRegion.x_mv_int;
          rResizerMv.pf.x = eisRegion.x_mv_float;
          rResizerMv.p.y = eisRegion.y_mv_int;
          rResizerMv.pf.y = eisRegion.y_mv_float;
          rSensorMv = inv_transform(rFactor.mSensor2Resizer, rResizerMv);
        } else {
          isResizedDomain = MFALSE;
          rSensorMv.p.x = eisRegion.x_mv_int;
          rSensorMv.pf.x = eisRegion.x_mv_float;
          rSensorMv.p.y = eisRegion.y_mv_int;
          rSensorMv.pf.y = eisRegion.y_mv_float;
          rResizerMv = transform(rFactor.mSensor2Resizer, rSensorMv);
        }
#else
        // eis in resized domain
        if (EIS_MODE_IS_EIS_12_ENABLED(uEisMode)) {
          const MSize& resizer = rFactor.mP1ResizerSize;
          rResizerMv.p.x = eisRegion.x_int -
                           (resizer.w * (uEisFactor - 100) / 2 / uEisFactor);
          rResizerMv.pf.x = eisRegion.x_float;
          rResizerMv.p.y = eisRegion.y_int -
                           (resizer.h * (uEisFactor - 100) / 2 / uEisFactor);
          rResizerMv.pf.y = eisRegion.y_float;
          rSensorMv = inv_transform(rFactor.mSensor2Resizer, rResizerMv);
        } else {
          rResizerMv.p.x = 0;
          rResizerMv.pf.x = 0.0f;
          rResizerMv.p.y = 0;
          rResizerMv.pf.y = 0.0f;
        }
#endif
        MY_LOGD_IF(
            mLogLevel > 1, "mv (%s): (%d, %d, %d, %d) -> (%d, %d, %d, %d)",
            isResizedDomain ? "r->s" : "s->r", rResizerMv.p.x, rResizerMv.pf.x,
            rResizerMv.p.y, rResizerMv.pf.y, rSensorMv.p.x, rSensorMv.pf.x,
            rSensorMv.p.y, rSensorMv.pf.y);
        // rFactor.mActiveEisMv = inv_transform(rFactor.tranActive2Sensor,
        // rFactor.mSensorEisMv);
        rFactor.mSensor2Active.transform(rFactor.mSensorEisMv.p,
                                         rFactor.mActiveEisMv.p);
        // FIXME: ignore float?
        // rFactor.mSensor2Active.transform(rFactor.mSensorEisMv.pf,
        // rFactor.mActiveEisMv.pf);
        MY_LOGD_IF(mLogLevel > 1, "mv in active %d/%d, %d/%d",
                   rFactor.mActiveEisMv.p.x, rFactor.mActiveEisMv.pf.x,
                   rFactor.mActiveEisMv.p.y, rFactor.mActiveEisMv.pf.y);
      } else {
        rFactor.mEnableEis = MFALSE;
        memset(&rFactor.mActiveEisMv, 0, sizeof(vector_f));
        memset(&rFactor.mSensorEisMv, 0, sizeof(vector_f));
        memset(&rFactor.mResizerEisMv, 0, sizeof(vector_f));
      }
    }

    return pFactor;
  }
}

MBOOL
CropCalculator::queryEisRegion(const IMetadata* pInHalMeta,
                               eis_region& region) const {
  IMetadata::IEntry entry = pInHalMeta->entryFor(MTK_EIS_REGION);
#if SUPPORT_EIS_MV
  // get EIS's motion vector
  if (entry.count() > 8) {
    MINT32 x_mv = entry.itemAt(6, Type2Type<MINT32>());
    MINT32 y_mv = entry.itemAt(7, Type2Type<MINT32>());
    region.is_from_zzr = entry.itemAt(8, Type2Type<MINT32>());
    MBOOL x_mv_negative = x_mv >> 31;
    MBOOL y_mv_negative = y_mv >> 31;
    // convert to positive for getting parts of int and float if negative
    if (x_mv_negative)
      x_mv = ~x_mv + 1;
    if (y_mv_negative)
      y_mv = ~y_mv + 1;
    region.x_mv_int = (x_mv & (~0xFF)) >> 8;
    region.x_mv_float = (x_mv & (0xFF)) << 31;
    if (x_mv_negative) {
      region.x_mv_int = ~region.x_mv_int + 1;
      region.x_mv_float = ~region.x_mv_float + 1;
    }
    region.y_mv_int = (y_mv & (~0xFF)) >> 8;
    region.y_mv_float = (y_mv & (0xFF)) << 31;
    if (y_mv_negative) {
      region.y_mv_int = ~region.y_mv_int + 1;
      region.y_mv_float = ~region.x_mv_float + 1;
    }
    MY_LOGD_IF(mLogLevel, "EIS MV:%d, %d, %d", region.s.w, region.s.h,
               region.is_from_zzr);
  }
#endif
  // get EIS's region
  if (entry.count() > 5) {
    region.x_int = entry.itemAt(0, Type2Type<MINT32>());
    region.x_float = entry.itemAt(1, Type2Type<MINT32>());
    region.y_int = entry.itemAt(2, Type2Type<MINT32>());
    region.y_float = entry.itemAt(3, Type2Type<MINT32>());
    region.s.w = entry.itemAt(4, Type2Type<MINT32>());
    region.s.h = entry.itemAt(5, Type2Type<MINT32>());
    MY_LOGD_IF(mLogLevel, "EIS Region: %d, %d, %d, %d, %dx%d", region.x_int,
               region.x_float, region.y_int, region.y_float, region.s.w,
               region.s.h);
    return MTRUE;
  }
  MY_LOGW("wrong eis region count %d", entry.count());
  return MFALSE;
}

MVOID
CropCalculator::evaluate(MSize const& srcSize,
                         MSize const& dstSize,
                         MRect& srcCrop) {
  // pillarbox
  if (srcSize.w * dstSize.h > srcSize.h * dstSize.w) {
    srcCrop.s.w = div_round(srcSize.h * dstSize.w, dstSize.h);
    srcCrop.s.h = srcSize.h;
    srcCrop.p.x = ((srcSize.w - srcCrop.s.w) >> 1);
    srcCrop.p.y = 0;
  } else {  // letterbox
    srcCrop.s.w = srcSize.w;
    srcCrop.s.h = div_round(srcSize.w * dstSize.h, dstSize.w);
    srcCrop.p.x = 0;
    srcCrop.p.y = ((srcSize.h - srcCrop.s.h) >> 1);
  }
}

/**
 * use source buffer as coordinate system to crop region while YUV reprocessing
 *
 * @param[in]  srcSize: the size of source buffer
 * @param[in]  dstSize: the size of target buffer
 * @param[in]  srcCropRegion: the rectangle to crop on source buffer from app's
 * metadata
 * @param[out] srcCrop:       the rectangle to crop on source buffer after
 * evaluating
 *
 */
MVOID
CropCalculator::evaluate(MSize const& srcSize,
                         MSize const& dstSize,
                         MRect const& srcCropRegion,
                         MRect& srcCrop) {
  srcCrop = MRect(srcCropRegion.p, srcCropRegion.s);
  // correct the boundary
  if (srcCrop.p.x < 0)
    srcCrop.p.x = 0;
  if (srcCrop.p.y < 0)
    srcCrop.p.y = 0;
  if (srcCrop.p.x + srcCrop.s.w > srcSize.w)
    srcCrop.s.w = srcSize.w - srcCrop.p.x;
  if (srcCrop.p.y + srcCrop.s.h > srcSize.h)
    srcCrop.s.h = srcSize.h - srcCrop.p.y;

  // pillarbox
  MINT32 tmp;
  if (srcCrop.s.w * dstSize.h > srcCrop.s.h * dstSize.w) {
    tmp = srcCrop.s.w;
    srcCrop.s.w = div_round(srcCrop.s.h * dstSize.w, dstSize.h);
    srcCrop.p.x += ((tmp - srcCrop.s.w) >> 1);
  } else {  // letterbox
    tmp = srcCrop.s.h;
    srcCrop.s.h = div_round(srcCrop.s.w * dstSize.h, dstSize.w);
    srcCrop.p.y += ((tmp - srcCrop.s.h) >> 1);
  }

  srcCrop.s.w &= ~(0x1);
  srcCrop.s.h &= ~(0x1);

  MY_LOGD(
      "srcSize:(%dx%d) dstSize:(%dx%d) srcCropRegion:(%d,%d)(%dx%d) "
      "srcCrop:(%d,%d)(%dx%d)",
      srcSize.w, srcSize.h, dstSize.w, dstSize.h, srcCropRegion.p.x,
      srcCropRegion.p.y, srcCropRegion.s.w, srcCropRegion.s.h, srcCrop.p.x,
      srcCrop.p.y, srcCrop.s.w, srcCrop.s.h);
}

MVOID
CropCalculator::evaluate(std::shared_ptr<Factor> pFactor,
                         MSize const& dstSize,
                         MRect& srcCrop,
                         MBOOL const bResized,
                         MBOOL const bCheckCropRegion) const {
  Factor& rFactor = *pFactor.get();
  MRect& rSensorCrop = rFactor.mSensorCrop;

  MRect validRegion;

  MSize& fullSize = rFactor.mSensorSize;
  int tl_x = std::max(0, rSensorCrop.p.x);
  int tl_y = std::max(0, rSensorCrop.p.y);
  int rb_x = std::min(fullSize.w, rSensorCrop.p.x + rSensorCrop.s.w);
  int rb_y = std::min(fullSize.h, rSensorCrop.p.y + rSensorCrop.s.h);

  validRegion.p.x = tl_x;
  validRegion.p.y = tl_y;
  validRegion.s.w = rb_x - tl_x;
  validRegion.s.h = rb_y - tl_y;

#define abs(x, y) ((x) > (y) ? (x) - (y) : (y) - (x))
#define FOV_DIFF_TOLERANCE (3)
  MRect s_viewcrop;
  // pillarbox
  if (validRegion.s.w * dstSize.h > validRegion.s.h * dstSize.w) {
    s_viewcrop.s.w = div_round(validRegion.s.h * dstSize.w, dstSize.h);
    s_viewcrop.s.h = validRegion.s.h;
    s_viewcrop.p.x =
        validRegion.p.x + ((validRegion.s.w - s_viewcrop.s.w) >> 1);
    if (s_viewcrop.p.x < 0 && abs(s_viewcrop.p.x, 0) < FOV_DIFF_TOLERANCE)
      s_viewcrop.p.x = 0;
    s_viewcrop.p.y = validRegion.p.y;
  } else {  // letterbox
    s_viewcrop.s.w = validRegion.s.w;
    s_viewcrop.s.h = div_round(validRegion.s.w * dstSize.h, dstSize.w);
    s_viewcrop.p.x = validRegion.p.x;
    s_viewcrop.p.y =
        validRegion.p.y + ((validRegion.s.h - s_viewcrop.s.h) >> 1);
    if (s_viewcrop.p.y < 0 && abs(s_viewcrop.p.y, 0) < FOV_DIFF_TOLERANCE) {
      s_viewcrop.p.y = 0;
    }
  }
  MY_LOGD_IF(mLogLevel > 1,
             "s_cropRegion(%d, %d, %dx%d), dst %dx%d, view crop(%d, %d, %dx%d)",
             validRegion.p.x, validRegion.p.y, validRegion.s.w, validRegion.s.h,
             dstSize.w, dstSize.h, s_viewcrop.p.x, s_viewcrop.p.y,
             s_viewcrop.s.w, s_viewcrop.s.h);
#undef FOV_DIFF_TOLERANCE

  float ratio_s = static_cast<float>(rFactor.mP1SensorCrop.s.w) /
                  static_cast<float>(rFactor.mP1SensorCrop.s.h);
  float ratio_d =
      static_cast<float>(s_viewcrop.s.w) / static_cast<float>(s_viewcrop.s.h);
  MY_LOGD_IF(mLogLevel > 1, "ratio_s:%f ratio_d:%f", ratio_s, ratio_d);

  // handle HAL3 sensor mode 16:9 FOV
  if ((s_viewcrop.p.x < 0 || s_viewcrop.p.y < 0) &&
      abs(ratio_s, ratio_d) < 0.1f) {
    MRect refined = s_viewcrop;
    float ratio = static_cast<float>(rFactor.mP1SensorCrop.s.h) /
                  static_cast<float>(s_viewcrop.s.h);
    refined.s.w = s_viewcrop.s.w * ratio;
    refined.s.h = s_viewcrop.s.h * ratio;
    refined.p.x = s_viewcrop.p.x + ((s_viewcrop.s.w - refined.s.w) >> 1);
    refined.p.y = s_viewcrop.p.y + ((s_viewcrop.s.h - refined.s.h) >> 1);
    //
    s_viewcrop = refined;
    MY_LOGD_IF(mLogLevel > 1,
               "refine negative crop ratio %f r.s(%dx%d) r.p(%d, %d)", ratio,
               refined.s.w, refined.s.h, refined.p.x, refined.p.y);
  }
  //
  MY_LOGD_IF(mLogLevel > 1, "p1 sensor crop(%d, %d,%dx%d), %d, %d",
             rFactor.mP1SensorCrop.p.x, rFactor.mP1SensorCrop.p.y,
             rFactor.mP1SensorCrop.s.w, rFactor.mP1SensorCrop.s.h,
             s_viewcrop.s.w * rFactor.mP1SensorCrop.s.h,
             s_viewcrop.s.h * rFactor.mP1SensorCrop.s.w);
#undef abs
  if (bResized) {
    MRect r_viewcrop = transform(rFactor.mSensor2Resizer, s_viewcrop);
    srcCrop.s = r_viewcrop.s;
    srcCrop.p = r_viewcrop.p + rFactor.mResizerEisMv.p;

    // make sure hw limitation
    srcCrop.s.w &= ~(0x1);
    srcCrop.s.h &= ~(0x1);

    // check boundary
    if (refineBoundary(rFactor.mP1ResizerSize, srcCrop)) {
      MY_LOGW_IF(mLogLevel, "[FIXME] need to check crop!");
      rFactor.dump();
    }

  } else {
    srcCrop.s = s_viewcrop.s;
    srcCrop.p = s_viewcrop.p + rFactor.mSensorEisMv.p;

    // crop valid region
    if (bCheckCropRegion && rFactor.mP2RegionCrop.s.w > 0) {
      MRect validCrop = rFactor.mP2RegionCrop;
      // 1. move to valid region
      if (validCrop.p.x < srcCrop.p.x) {
        validCrop.p.x = srcCrop.p.x;
      }
      if (validCrop.p.y < srcCrop.p.y) {
        validCrop.p.y = srcCrop.p.y;
      }
      if (validCrop.p.x + validCrop.s.w > srcCrop.p.x + srcCrop.s.w) {
        validCrop.s.w = srcCrop.p.x + srcCrop.s.w - validCrop.p.x;
      }
      if (validCrop.p.y + validCrop.s.h > srcCrop.p.y + srcCrop.s.h) {
        validCrop.s.h = srcCrop.p.y + srcCrop.s.h - validCrop.p.y;
      }

      // correct aspect ratio of crop region
      if (srcCrop.s.w * validCrop.s.h >=
          validCrop.s.w * srcCrop.s.h) {  // pillar box
        validCrop.s.h = validCrop.s.w * srcCrop.s.h / srcCrop.s.w;
        validCrop.p.y += (srcCrop.s.h - validCrop.s.h) / 2;
      } else {  // letter box
        validCrop.s.w = validCrop.s.h * srcCrop.s.w / srcCrop.s.h;
        validCrop.p.x += (srcCrop.s.w - validCrop.s.w) / 2;
      }
      MY_LOGD("change crop region from (%d,%d)(%dx%d) to (%d,%d)(%dx%d)",
              srcCrop.p.x, srcCrop.p.y, srcCrop.s.w, srcCrop.s.h, validCrop.p.x,
              validCrop.p.y, validCrop.s.w, validCrop.s.h);

      srcCrop = validCrop;
    }

    // make sure hw limitation
    srcCrop.s.w &= ~(0x1);
    srcCrop.s.h &= ~(0x1);

    // check boundary
    if (refineBoundary(rFactor.mSensorSize, srcCrop)) {
      MY_LOGW_IF(mLogLevel, "[FIXME] need to check crop!");
      rFactor.dump();
    }
  }

  MY_LOGD_IF(mLogLevel > 1, "resized %d, crop (%d.%d)(%dx%d)", bResized,
             srcCrop.p.x, srcCrop.p.y, srcCrop.s.w, srcCrop.s.h);
}

MBOOL
CropCalculator::refineBoundary(MSize const& bufSize, MRect& crop) const {
  // tolerance
  if (crop.p.x == -1)
    crop.p.x = 0;

  if (crop.p.y == -1)
    crop.p.y = 0;

  MBOOL isRefined = MFALSE;
  MRect refined = crop;
  if (crop.p.x < 0) {
    refined.p.x = 0;
    isRefined = MTRUE;
  }
  if (crop.p.y < 0) {
    refined.p.y = 0;
    isRefined = MTRUE;
  }

  if ((refined.p.x + crop.s.w) > bufSize.w) {
    refined.s.w = bufSize.w - refined.p.x;
    isRefined = MTRUE;
  }
  if ((refined.p.y + crop.s.h) > bufSize.h) {
    refined.s.h = bufSize.h - refined.p.y;
    isRefined = MTRUE;
  }

  if (isRefined) {
    // make sure hw limitation
    refined.s.w &= ~(0x1);
    refined.s.h &= ~(0x1);

    MY_LOGW_IF(
        mLogLevel,
        "buffer size:%dx%d, crop(%d,%d)(%dx%d) -> refined crop(%d,%d)(%dx%d)",
        bufSize.w, bufSize.h, crop.p.x, crop.p.y, crop.s.w, crop.s.h,
        refined.p.x, refined.p.y, refined.s.w, refined.s.h);
    crop = refined;
  }
  return isRefined;
}

MVOID
CropCalculator::refineSize(MSize const& srcSize,
                           MSize const& dstSize,
                           MRect& srcCrop) {
  MRect srcCropRegion = srcCrop;
  srcCrop.s.w = div_round(dstSize.w * srcCrop.s.w, srcSize.w);
  srcCrop.s.h = div_round(dstSize.h * srcCrop.s.h, srcSize.h);
  srcCrop.s.w &= ~(0x1);
  srcCrop.s.h &= ~(0x1);

  srcCrop.p.x = div_round(srcCropRegion.p.x * dstSize.w, srcSize.w);
  srcCrop.p.y = div_round(srcCropRegion.p.y * dstSize.h, srcSize.h);

  MY_LOGD(
      "srcSize:(%dx%d) dstSize:(%dx%d) original srcCropRegion:(%d,%d)(%dx%d) "
      "final srcCrop:(%d,%d)(%dx%d)\n",
      srcSize.w, srcSize.h, dstSize.w, dstSize.h, srcCropRegion.p.x,
      srcCropRegion.p.y, srcCropRegion.s.w, srcCropRegion.s.h, srcCrop.p.x,
      srcCrop.p.y, srcCrop.s.w, srcCrop.s.h);
}

MBOOL
CropCalculator::Factor::isEqual(std::shared_ptr<Factor> pFactor) const {
  if (pFactor->mEnableEis == MTRUE)
    return MFALSE;

  Factor& rFactor = *pFactor;
  if (mP1SensorCrop == rFactor.mP1SensorCrop &&
      mP1ResizerSize == rFactor.mP1ResizerSize &&
      mP1DmaCrop == rFactor.mP1DmaCrop && mActiveCrop == rFactor.mActiveCrop &&
      mSensorMode == rFactor.mSensorMode &&
      mP2RegionCrop == rFactor.mP2RegionCrop &&
      (rFactor.mHasTGCrop ? (mSensorCrop == rFactor.mSensorCrop) : true)) {
    return MTRUE;
  }

  return MFALSE;
}

MVOID
CropCalculator::Factor::dump() const {
  MY_LOGD(
      "p1 sensro crop(%d,%d,%dx%d), resizer size(%dx%d), crop dma(%d,%d,%dx%d)",
      mP1SensorCrop.p.x, mP1SensorCrop.p.y, mP1SensorCrop.s.w,
      mP1SensorCrop.s.h, mP1ResizerSize.w, mP1ResizerSize.h, mP1DmaCrop.p.x,
      mP1DmaCrop.p.y, mP1DmaCrop.s.w, mP1DmaCrop.s.h);

  mActive2Sensor.dump("tran active to sensor");

  MY_LOGD("tran sensor to resized o %d, %d, s %dx%d -> %dx%d",
          mSensor2Resizer.tarOrigin.x, mSensor2Resizer.tarOrigin.y,
          mSensor2Resizer.oldScale.w, mSensor2Resizer.oldScale.h,
          mSensor2Resizer.newScale.w, mSensor2Resizer.newScale.h);
  MY_LOGD("modified active crop %d, %d, %dx%d", mActiveCrop.p.x,
          mActiveCrop.p.y, mActiveCrop.s.w, mActiveCrop.s.h);
  MY_LOGD("isEisOn %d", mEnableEis);
  MY_LOGD("mv in active %d/%d, %d/%d", mActiveEisMv.p.x, mActiveEisMv.pf.x,
          mActiveEisMv.p.y, mActiveEisMv.pf.y);
  MY_LOGD("mv in sensor %d/%d, %d/%d", mSensorEisMv.p.x, mSensorEisMv.pf.x,
          mSensorEisMv.p.y, mSensorEisMv.pf.y);
  MY_LOGD("mv in resized %d/%d, %d/%d", mResizerEisMv.p.x, mResizerEisMv.pf.x,
          mResizerEisMv.p.y, mResizerEisMv.pf.y);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  FovCalculator Implementation.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
FovCalculator::FovCalculator(const std::vector<MINT32>& sensorIndexes,
                             const MBOOL isDualCam)
    : mEnable(MTRUE), mIsDualCam(isDualCam) {
  mEnable =
      (NSCam::Utils::Properties::property_get_int32(
           "vendor.debug.camera.p2.enable.dualfov", ENABLE_DUAL_FOV_CROP) > 0);
  MY_LOGD("ctor:%p, isDualCam:%d, enable:%d", this, mIsDualCam, mEnable);
  init(sensorIndexes);
}

auto FovCalculator::getIsEnable() const -> MBOOL {
  return mIsDualCam && mEnable;
}

auto FovCalculator::getFovInfo(MINT32 sensorIndex, FovInfo& fovInfo) const
    -> MBOOL {
  MBOOL ret = MFALSE;
  if (mIsDualCam && mEnable) {
    if (mFOVInfos.count(sensorIndex) > 0) {
      fovInfo = mFOVInfos.at(sensorIndex);
      ret = MTRUE;
    } else {
      MY_LOGW("failed to get fov info, invalid sensorIndex:%d", sensorIndex);
    }
  }
  return ret;
}

auto FovCalculator::updateFovInfo(const std::vector<MINT32>& sensorIndexes)
    -> MVOID {
  if (mIsDualCam && mEnable) {
    for (MINT32 sensorIndex : sensorIndexes) {
      FovInfo fovInfo;
      uint32_t junkStride = 0;
      if (IStereoSizeProvider::getInstance()->getPass1Size(
              {sensorIndex, eImgFmt_BAYER10, STEREO_DMA_PORT::FULL_RAW,
               StereoHAL::eSTEREO_SCENARIO_CAPTURE},
               // below are outputs
               fovInfo.mFOVCropRegion,
               fovInfo.mDestinationSize,
               junkStride)) {
          MY_LOGD("update fovInfo, sensorIndex: %d, region(x, y, w, h): "
                  "(%d, %d, %d, %d), dstSize:(%d, %d)",
              sensorIndex,
              fovInfo.mFOVCropRegion.p.x, fovInfo.mFOVCropRegion.p.y,
              fovInfo.mFOVCropRegion.s.w, fovInfo.mFOVCropRegion.s.h,
              fovInfo.mDestinationSize.w, fovInfo.mDestinationSize.h);
        mFOVInfos[sensorIndex] = fovInfo;
      } else {
          MY_LOGW("failed to get sensorIndex: %d fov info", sensorIndex);
      }
    }
  }
}

auto FovCalculator::transform(MINT32 sensorIndex,
                              const MPoint& inPoint,
                              MPoint& outPoint) const -> MBOOL {
  MBOOL ret = MFALSE;
  if (mIsDualCam && mEnable) {
    FovInfo fovInfo;
    if (getFovInfo(sensorIndex, fovInfo)) {
      auto trans = [](float in, float offset, float oldLength,
                      float newLength) -> float {
        return (in - offset) * (newLength / oldLength);
      };
      outPoint.x =
          trans(inPoint.x, fovInfo.mFOVCropRegion.p.x,
                fovInfo.mFOVCropRegion.s.w, fovInfo.mDestinationSize.w);
      outPoint.y =
          trans(inPoint.y, fovInfo.mFOVCropRegion.p.y,
                fovInfo.mFOVCropRegion.s.h, fovInfo.mDestinationSize.h);
      ret = MTRUE;
    } else {
      MY_LOGW("failed to get fov info, sensorIndex:%d, inSize:(%dx%d)",
              sensorIndex, inPoint.x, inPoint.y);
    }
  }
  return ret;
}

auto FovCalculator::transform(MINT32 sensorIndex,
                              const MPoint& inLeftTop,
                              const MPoint& inRightBottom,
                              MPoint& outLeftTop,
                              MPoint& outRightBottom) const -> MBOOL {
  MBOOL ret = MFALSE;
  if (mIsDualCam && mEnable) {
    FovInfo fovInfo;
    if (getFovInfo(sensorIndex, fovInfo)) {
      auto& fovRect = fovInfo.mFOVCropRegion;
      auto& dstSize = fovInfo.mDestinationSize;

      auto intersect = [](MRect const& inRect, MRect const& fovRect) -> MRect {
        MINT32 x1 = std::max(inRect.p.x, fovRect.p.x);
        MINT32 x2 =
            std::min(inRect.p.x + inRect.s.w, fovRect.p.x + fovRect.s.w);
        MINT32 y1 = std::max(inRect.p.y, fovRect.p.y);
        MINT32 y2 =
            std::min(inRect.p.y + inRect.s.h, fovRect.p.y + fovRect.s.h);

        if (x2 >= x1 && y2 >= y1) {
          return MRect(MPoint(x1, y1), MSize(x2 - x1, y2 - y1));
        }

        // face rectangle is out of FOVCropRegion
        return MRect(fovRect.p, MSize(0, 0));
      };

      auto trans = [](float in, float offset, float oldLength,
                      float newLength) -> float {
        return (in - offset) * (newLength / oldLength);
      };

      auto adjustRect = intersect(MRect(inLeftTop, inRightBottom), fovRect);

      outLeftTop.x = trans(adjustRect.p.x, fovRect.p.x, fovRect.s.w, dstSize.w);
      outLeftTop.y = trans(adjustRect.p.y, fovRect.p.y, fovRect.s.h, dstSize.h);
      outRightBottom.x = trans(adjustRect.p.x + adjustRect.s.w, fovRect.p.x,
                               fovRect.s.w, dstSize.w);
      outRightBottom.y = trans(adjustRect.p.y + adjustRect.s.h, fovRect.p.y,
                               fovRect.s.h, dstSize.h);

      ret = MTRUE;
    } else {
      MY_LOGW("failed to get fov info, sensorIndex:%d, inSize:(%dx%d)(%dx%d)",
              sensorIndex, inLeftTop.x, inLeftTop.y, inRightBottom.x,
              inRightBottom.y);
    }
  }
  return ret;
}

auto FovCalculator::init(const std::vector<MINT32>& sensorIndexes) -> MVOID {
  SCOPED_TRACER();

  if (mIsDualCam && mEnable) {
    for (MINT32 sensorIndex : sensorIndexes) {
      FovInfo fovInfo;
      uint32_t junkStride = 0;
      if (IStereoSizeProvider::getInstance()->getPass1Size(
              {sensorIndex, eImgFmt_BAYER10, STEREO_DMA_PORT::FULL_RAW,
               StereoHAL::eSTEREO_SCENARIO_CAPTURE,
               StereoSettingProvider::getBasePreviewCropRatio()},
               // below are outputs
               fovInfo.mFOVCropRegion,
               fovInfo.mDestinationSize,
               junkStride)) {
        mFOVInfos.insert({sensorIndex, fovInfo});
        MY_LOGD(
            "add fovInfo, sensorIndex:%d, region(x, y, w, h):(%d, %d, %d, %d), "
            "dstSize:(%d, %d)",
            sensorIndex, fovInfo.mFOVCropRegion.p.x, fovInfo.mFOVCropRegion.p.y,
            fovInfo.mFOVCropRegion.s.w, fovInfo.mFOVCropRegion.s.h,
            fovInfo.mDestinationSize.w, fovInfo.mDestinationSize.h);
      }
    }
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IHolder Implementation.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
std::unique_ptr<IHolder> IHolder::createResizerInstance(
    mcam::IImageBuffer* pBuf,
    const MSize& size) {
  auto pHolder = std::make_unique<BufResizer>(pBuf, size);
  return pHolder;
}

IHolder::~IHolder() {}

// calculate gcd/lcm
int gcd(int num1, int num2) {
  for (;;) {
    if (num1 == 0)
      return num2;
    num2 %= num1;
    if (num2 == 0)
      return num1;
    num1 %= num2;
  }
}

int lcm(int num1, int num2) {
  int temp = gcd(num1, num2);

  return temp ? (num1 / temp * num2) : 0;
}

// HW input has the alignment limiation = 128 bit align = 16 byte align
#define HW_INPUT_STRIDE_LIMITATION 128
// only the following bits per pixel needs to handle explicitly
std::map<HwStrideAlignment::BitPerPixel, HwStrideAlignment::WidthAlign>
    HwStrideAlignment::ALIGNMENT_WIDTH = {
        {8, lcm(8, HW_INPUT_STRIDE_LIMITATION) / 8},
        {10, lcm(10, HW_INPUT_STRIDE_LIMITATION) / 10},
        {12, lcm(12, HW_INPUT_STRIDE_LIMITATION) / 12},
        {14, lcm(14, HW_INPUT_STRIDE_LIMITATION) / 14},
        {16, lcm(16, HW_INPUT_STRIDE_LIMITATION) / 16}};
// height alignment
std::map<HwStrideAlignment::BitPerPixel, HwStrideAlignment::HeightAlign>
    HwStrideAlignment::ALIGNMENT_HEIGHT = {
        // 10bit yuv has the 4 pixel hight align for mdp
        {10, lcm(10, 8) / 10}};

MSize HwStrideAlignment::queryFormatAlignment(const Format_T& fmt,
                                              const MSize& currentAlignment) {
  MSize resultAlignment = currentAlignment;
  // alignment check
  int bitSize = Utils::Format::queryPlaneBitsPerPixel(fmt, 0);
  if (HwStrideAlignment::ALIGNMENT_WIDTH.count(bitSize)) {
    int alignment_w = HwStrideAlignment::ALIGNMENT_WIDTH[bitSize];
    int alignment_h = HwStrideAlignment::ALIGNMENT_HEIGHT[bitSize];
    if (currentAlignment.w == 0) {
      resultAlignment.w = alignment_w;
    } else {
      int lcm_align = lcm(currentAlignment.w, alignment_w);
      resultAlignment.w = lcm_align;
    }
    if (currentAlignment.h == 0) {
      resultAlignment.h = alignment_h;
    } else {
      int lcm_align = lcm(currentAlignment.h, alignment_h);
      resultAlignment.h = lcm_align;
    }
  }
  return resultAlignment;
}


MBOOL PlatformCapability::mData[HWCap_SIZE] = {MFALSE};
MBOOL PlatformCapability::mReady[HWCap_SIZE] = {MFALSE};

MBOOL
PlatformCapability::isSupport(HWCapability cap) {
  if (mReady[cap])
    return mData[cap];

  MBOOL isValid = MTRUE;
  MUINT32 dipInfo = (MUINT32)(-1);
  switch (cap) {
    case HWCap_P1RRZO:
      NSImgStream::IImgStream::queryImgsysInfo(IMG_SYS_INFO_DIPVERSION,
                                               dipInfo);
      mData[cap] = MFALSE;
      break;
    case HWCap_Support10Bits:
      mData[cap] = NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.p2c.10bits.enable", 1);
      break;
    default:
      isValid = MFALSE;
      break;
  }

  if (isValid) {
    mReady[cap] = MTRUE;
    return mData[cap];
  }
  MY_LOGE("invalid cap:%d", cap);
  return MFALSE;
}

MVOID
PlatformCapability::setSupport(HWCapability cap, MBOOL issupport) {
  mData[cap] = issupport;
  mReady[cap] = MTRUE;
}

}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
