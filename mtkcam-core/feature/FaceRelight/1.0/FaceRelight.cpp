/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2021. All rights reserved.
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
#define LOG_TAG "face_relight"

#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/std/Time.h>
#include <mtkcam-interfaces/utils/std/StlUtils.h>
#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3ACommon.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/hw/IFDContainer.h>
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>

#include <mtkcam-core/feature/featurePipe/CaptureNddProvider.h>
#include <mtkcam-core/feature/featurePipe/CaptureOdtUtil.h>

#include <mutex>
#include <memory>
#include <vector>
#include <unordered_map>

#include "include/FaceRelight.h"

#define NDD_STAGE NSIspTuning::EStage_AIFR

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_LIB_FR);

#define MyLogV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MyLogD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MyLogI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MyLogW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MyLogE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MyLogF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)

#define USAGE (mcam::eBUFFER_USAGE_SW_MASK | \
               mcam::eBUFFER_USAGE_HW_CAMERA_MASK)

using mcam::IImageBuffer;
using mtk::hal3a::mtk_hal3a_awb_info;

using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureTuningProvider;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureNddProvider;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureOdtUtil;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::DumpData;
using NSCam::TuningUtils::eCategory;

MINT32 g_force_en = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.aicapture.fr.en", -1);

MINT32 g_force_odt_en = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.aicapture.fr.odt.en", -1);

namespace NSCam {
namespace FR {

FaceRelight::FaceRelight(std::shared_ptr<MtkCameraFaceMetadata> face_data,
        std::shared_ptr<isp_frnvramgroup_Param> tuning) {
  timestamp_ = NSCam::Utils::TimeTool::getReadableTime();

  processor_ = decltype(processor_)(MTKFRCore::createInstance(FRCORE_OBJ_SW),
          [](MTKFRCore* p) {p->destroyInstance();});

  if (processor_ == nullptr) {
    MyLogF("cannot create MTKFRCore");
  }

  face_data_ = face_data;

  tuning_ = tuning;
}

FaceRelight::FaceRelight() {
  timestamp_ = NSCam::Utils::TimeTool::getReadableTime();

  processor_ = decltype(processor_)(MTKFRCore::createInstance(FRCORE_OBJ_SW),
          [](MTKFRCore* p) {p->destroyInstance();});

  if (processor_ == nullptr) {
    MyLogF("cannot create MTKFRCore");
  }

  face_data_ = std::make_shared<MtkCameraFaceMetadata>();

  tuning_ = std::make_shared<isp_frnvramgroup_Param>();
}

FaceRelight::~FaceRelight() {
  MyLogD("~FaceRelight");
  for (auto && buf : wm_dma_) {
    buf->unlockBuf("FR");
  }
}

void FaceRelight::init(const IFaceRelight::Config &cfg) {
  cfg_ = cfg;

  if (face_data_ == nullptr) {
    MyLogF("no face information");
    return;
  }

  int32_t face_num = face_data_->number_of_faces;
  if (face_num > FRCORE_MAX_FACE_NUM) {
    MyLogF("invalid face num: %d", face_num);
  }

  fr_in_.faceData.face_num = face_num;
  for (int i = 0; i < face_num; i++) {
    auto& info = fr_in_.faceData.faceInfo[i];
    info.x0 = face_data_->faces_origin[i].rect[0];
    info.y0 = face_data_->faces_origin[i].rect[1];
    info.x1 = face_data_->faces_origin[i].rect[2];
    info.y1 = face_data_->faces_origin[i].rect[3];
    info.rip_dir = face_data_->posInfo[i].rip_dir;
    info.rop_dir = face_data_->posInfo[i].rop_dir;
    MyLogD("%d-th face: [%d,%d,%d,%d] [%d,%d]", i, info.x0, info.y0, info.x1,
            info.y1, info.rip_dir, info.rop_dir);
  }

  // set AE/AWB info
  if (cfg.hal_meta == nullptr) {
    MyLogF("no hal meta");
    return;
  }
  set3AInfo(cfg.hal_meta);

  fr_in_.gen_skin_map_width = cfg_.skin_yuv_size.w;
  fr_in_.gen_skin_map_height = cfg_.skin_yuv_size.h;
  fr_in_.gen_lsm_width = lsm_yuv_size_.w;
  fr_in_.gen_lsm_height = lsm_yuv_size_.h;
  fr_in_.relighting_width = cfg_.input_yuv_size.w;
  fr_in_.relighting_height = cfg_.input_yuv_size.h;
  fr_in_.output_width = cfg_.output_yuv_size.w;
  fr_in_.output_height = cfg_.output_yuv_size.h;

  // dumpInfo
  eCategory category;
  DumpData dump_data;
  dump_data.mStage = NDD_STAGE;
  dump_data.mSensorId = cfg_.sensor_id;
  CaptureNddProvider::prepareNDDData(
      *cfg.hal_meta, dump_data, category, ndd_data_);
  fr_in_.dumpInfo.pNddData = reinterpret_cast<void *>(&ndd_data_);

  // TuningUtils
  fr_in_.nvramInfo.pNvram = reinterpret_cast<void*>(tuning_.get());

  odtReadBack();

  MyLogD("skin_map_yuv=%ux%u, lsm_map_yuv=%ux%u, in:%ux%u, out:%ux%u",
          fr_in_.gen_skin_map_width, fr_in_.gen_skin_map_height,
          fr_in_.gen_lsm_width, fr_in_.gen_lsm_height,
          fr_in_.relighting_width, fr_in_.relighting_height,
          fr_in_.output_width, fr_in_.output_height);

  processor_->FRCoreInit(&fr_in_);
  processor_->FRCoreFeatureCtrlGetWorkBufInfo(&wm_info_);

  is_init = MTRUE;
}

void FaceRelight::odtReadBack() {
  auto odt = std::make_shared<CaptureOdtUtil>(cfg_.sensor_id);

  if (odt->is_enable() == 0) {
    return;
  }

  auto odt_util = NSCam::TuningUtils::IOdtUtils::getInstance(cfg_.sensor_id);
  // get odt idx
  int idx = -1;
  for (auto i = 0; i < 8; i++) {
    auto info = odt_util->get_cfg_info(eModule::kAIFR_IN_TUNING_PARA,
            NDD_STAGE, i, 0);
    if (info.error == NSCam::TuningUtils::kOK) {
      idx = i;
      break;
    }
  }

  if (idx == -1) {
    MyLogF("cannot find fr odt idx");
  }

  // readback nvramInfo
  odt->readData(tuning_.get(), sizeof(isp_frnvramgroup_Param),
          eModule::kAIFR_IN_TUNING_PARA, NDD_STAGE, idx, 0);

  // read back face data
  odt->readData(&fr_in_.faceData, sizeof(FRCORE_FACE_DATA),
          eModule::kAIFR_IN_FACEINFO, NDD_STAGE, idx, 0);

  auto face_num = fr_in_.faceData.face_num;
  for (int i = 0; i < face_num; i++) {
    auto& info = fr_in_.faceData.faceInfo[i];
    MyLogD("%d-th face: [%d,%d,%d,%d] [%d,%d]", i, info.x0, info.y0, info.x1,
            info.y1, info.rip_dir, info.rop_dir);
  }

  // read back awb info
  odt->readData(fr_in_.awbInfo, sizeof(FRCORE_AWB_INFO_T),
          eModule::kAIFR_IN_AWBINFO, NDD_STAGE, idx, 0);
}

void FaceRelight::set3AInfo(const IMetadata *meta) {
  IMetadata::Memory mem;

  if (!IMetadata::getEntry<IMetadata::Memory>(meta,
              MTK_3A_AWB_PERFRAME_RESULT, mem)) {
    MyLogW("cannot parse MTK_3A_AWB_PERFRAME_RESULT");
    return;
  }

  if (mem.size() != sizeof(struct mtk_hal3a_awb_info)) {
    MyLogF("size mismatch:%zu vs %zu", mem.size(),
            sizeof(struct mtk_hal3a_awb_info));
    return;
  }

  auto awb = reinterpret_cast<const struct mtk_hal3a_awb_info*>(mem.array());

  // set AWB information
  {
    static_assert(mtk::hal3a::AWB_LIGHT_SRC_NUM ==
            FRCORE_AWB_LIGHT_NUM, "AWB light num mismatch");

    awb_info_ = std::make_unique<FRCORE_AWB_INFO_T>();
    if (awb_info_ == nullptr) {
      MyLogF("fail to create awb_info");
      return;
    }

    MyLogD("set AWB info");

    const size_t size = FRCORE_AWB_LIGHT_NUM * sizeof(int32_t);

    memcpy(awb_info_->rProb.i4P0, awb->awb_p0, size);
    memcpy(awb_info_->rProb.i4P1, awb->awb_p1, size);
    memcpy(awb_info_->rProb.i4P2, awb->awb_p2, size);
    memcpy(awb_info_->rProb.i4P, awb->awb_p, size);
    memcpy(awb_info_->rProb.i4P3, awb->awb_p3, size);
    memcpy(awb_info_->rProb.i4FinalGainProb, awb->final_gain_p, size);
    memcpy(awb_info_->rProb.i4FaceAstGainProb, awb->faceast_gain_p, size);

    awb_info_->rCurrentFullAWBGain.i4R = awb->full_gain.r_x512;
    awb_info_->rCurrentFullAWBGain.i4G = awb->full_gain.g_x512;
    awb_info_->rCurrentFullAWBGain.i4B = awb->full_gain.b_x512;
    awb_info_->rAwbGainPref.i4R = awb->pref_gain.r_x512;
    awb_info_->rAwbGainPref.i4G = awb->pref_gain.g_x512;
    awb_info_->rAwbGainPref.i4B = awb->pref_gain.b_x512;
    awb_info_->rAwbGainNoPref.i4R = awb->nopref_gain.r_x512;
    awb_info_->rAwbGainNoPref.i4G = awb->nopref_gain.g_x512;
    awb_info_->rAwbGainNoPref.i4B = awb->nopref_gain.b_x512;
    awb_info_->i4CCT = awb->cct;

    fr_in_.awbInfo = awb_info_.get();
  }
}

void FaceRelight::queryWorkingMem(std::vector<MUINT32>& wm_size) {
  if (is_init == MFALSE) {
    MyLogF("should not be called before init");
    return;
  }

  if (wm_info_.bufNum >= FRCORE_MAX_WORK_BUF_NUM) {
    MyLogF("bufNum > FRCORE_MAX_WORK_BUF_NUM");
    return;
  }

  for (uint32_t i = 0; i < wm_info_.bufNum; i++) {
    wm_size.push_back(wm_info_.rBuf[i].size);
    MyLogD("%d-th wm size:%u", i, wm_info_.rBuf[i].size);
  }
}

void FaceRelight::
setWorkingMem(const std::vector<std::shared_ptr<IImageBuffer>> &input) {
  if (is_init == MFALSE) {
    MyLogF("should not be called before init");
    return;
  }

  if (wm_info_.bufNum >= FRCORE_MAX_WORK_BUF_NUM) {
    MyLogF("bufNum > FRCORE_MAX_WORK_BUF_NUM");
    return;
  }

  std::vector<std::shared_ptr<IImageBuffer>> reuse = input;
  for (uint32_t i = 0; i < wm_info_.bufNum; i++) {
    auto& info = wm_info_.rBuf[i];
    std::shared_ptr<IImageBuffer> buf = nullptr;

    // check if can use buffer in reuse
    for (auto it = reuse.begin(); it != reuse.end(); i++) {
      if ((*it)->getBufSizeInBytes(0) >= info.size) {
        MyLogD("%d-th wm size = %u; reuse buffer size = %zu", i,
                info.size, (*it)->getBufSizeInBytes(0));
        buf = *it;
        reuse.erase(it);
        break;
      }
    }

    // allocation buffer
    if (buf == nullptr) {
      auto param = mcam::IImageBufferAllocator::ImgParam::getBlobParam(
              info.size, USAGE);
      buf = mcam::IImageBufferAllocator::alloc("FR", "wm", param);
    }

    // lockBuf
    auto ret = buf->lockBuf("FR", USAGE);
    if (ret == MFALSE) {
      MyLogF("fail to lock buffer");
      return;
    }

    // push the buffer into wm_dma_
    wm_dma_.push_back(buf);

    // set wm
    auto& wm = wm_.rBuf[i];
    wm = info;
    wm.fd = buf->getPlaneFD(0);
    wm.prBuff = reinterpret_cast<void*>(buf->getBufVA(0));
  }

  is_buf_set = MTRUE;
}


void FaceRelight::
skinMapCalculate(const IFaceRelight::skinMapCalculatePack& pack) {
  // check status
  if (is_init == MFALSE) {
    MyLogF("should not be called before init");
    return;
  }

  if (is_buf_set == MFALSE) {
    MyLogF("should not be called before setWorkingMem");
    return;
  }

  auto yuv = pack.skin_yuv;
  if (yuv == nullptr) {
    MyLogF("null yuv");
    return;
  }

  is_skin_cal_called = MTRUE;
  skin_map_process_in_.imgIn = reinterpret_cast<uint8_t*>(yuv->getBufVA(0));
  skin_map_process_in_.fd = yuv->getPlaneFD(0);
  skin_map_process_in_.stride = yuv->getBufStridesInBytes(0);

  {
    CAM_ULOGM_TAGLIFE("skinMapCalculate");
    // process
    MyLogD("skin map calculate+");
    processor_->FRCoreMainGenSkinMap(&skin_map_process_in_);
    MyLogD("skin map calculate-");
  }

  {
    std::lock_guard<std::mutex> lk(lock_);
    is_skin_cal_done = MTRUE;
  }

  skin_cal_cv_.notify_all();
}

void FaceRelight::waitSkinMapCalculation() {
  CAM_ULOGM_TAGLIFE("wait skin map cal");

  std::unique_lock<std::mutex> lk(lock_);

  if (is_skin_cal_done == MFALSE) {
    MyLogD("wait+");
    skin_cal_cv_.wait(lk);
    MyLogD("wait-");
  } else {
    MyLogD("wait-");
  }
}

void FaceRelight::relight(const IFaceRelight::relightPack& pack) {
  // check status
  if (is_init == MFALSE) {
    MyLogF("should not be called before init");
    return;
  }

  if (is_buf_set == MFALSE) {
    MyLogF("should not be called before setWorkingMem");
    return;
  }

  if (is_skin_cal_done == MFALSE) {
    MyLogF("should not be called before skinMapCalculate finished");
    return;
  }

  {
    CAM_ULOGM_TAGLIFE("LSM calculate");

    FRCORE_MAIN_GEN_LSM_IN_STRUCT in;

    auto yuv = pack.lsm_yuv;
    in.imgIn = reinterpret_cast<uint16_t*>(yuv->getBufVA(0));
    in.fd = yuv->getPlaneFD(0);
    in.stride = yuv->getBufStridesInBytes(0);

    // process
    MyLogD("LSM calculate+");
    processor_->FRCoreMainGenLSM(&in);
    MyLogD("LSM calculate-");
  }

  {
    CAM_ULOGM_TAGLIFE("Relighting");

    FRCORE_MAIN_RELIGHTING_IN_STRUCT in;

    auto in_buf = pack.input_yuv;
    in.imgIn = reinterpret_cast<uint16_t*>(in_buf->getBufVA(0));
    in.fd = in_buf->getPlaneFD(0);
    in.stride = in_buf->getBufStridesInBytes(0);

    FRCORE_MAIN_RELIGHTING_OUT_STRUCT out;

    auto out_buf = pack.output_yuv;
    out.imgOut = reinterpret_cast<uint16_t*>(out_buf->getBufVA(0));
    out.fd = out_buf->getPlaneFD(0);
    out.stride = out_buf->getBufStridesInBytes(0);

    MyLogD("relighting+");
    processor_->FRCoreMainRelighting(&in, &out);
    MyLogD("relighting-");
  }
}

MBOOL FaceRelight::isWorkingMemSet() {
  return is_buf_set;
}

MBOOL FaceRelight::isInited() {
  return is_init;
}

MBOOL FaceRelight::isSkinMapCalCalled() {
  return is_skin_cal_called;
}

std::shared_ptr<IFaceRelight>
IFaceRelight::createInstance(const Param& param) {
  if (g_force_en == 0) {
    MyLogI("force off face relight");
    return nullptr;
  }

  if (g_force_odt_en > 0) {
    MyLogI("force on face relight due to ODT");
    return std::make_shared<FaceRelight>();
  } else if (g_force_en == 0) {
    MyLogI("force off face relight due to ODT");
    return nullptr;
  }

  // check if face
  MINT64 ts = 0;
  if (!IMetadata::getEntry<MINT64>(param.hal_meta,
              MTK_P1NODE_FRAME_START_TIMESTAMP, ts)) {
    MyLogF("cannot parse MTK_P1NODE_FRAME_START_TIMESTAMP");
    return nullptr;
  }

  auto fd_container = IFDContainer::createInstance(LOG_TAG,
          IFDContainer::eFDContainer_ISP_Opt_Read);
  auto createFaceDataPtr = [&fd_container](
      const MINT64& tsStart,
      const MINT64& tsEnd) {
    using FaceData = vector<FD_DATATYPE*>;
    FaceData* pFaceData = new FaceData();
    (*pFaceData) = fd_container->queryLock(tsStart, tsEnd);
    using FaceDataPtr =
        std::unique_ptr<FaceData, std::function<MVOID(FaceData*)>>;
    return FaceDataPtr(pFaceData, [&fd_container](FaceData* p) {
        fd_container->queryUnlock(*p);
        delete p;
    });
  };

  auto faceDataPtr = createFaceDataPtr(ts - 500000000, ts);
  auto foundItem =
      std::find_if(faceDataPtr->rbegin(), faceDataPtr->rend(),
                   [](const FD_DATATYPE* e) { return e != nullptr; });

  if (foundItem == faceDataPtr->rend()) {
    MyLogW("timestamp:%" PRId64 " get FD failed", ts);
    return nullptr;
  }

  if ((*foundItem)->facedata.number_of_faces == 0) {
    MyLogD("face number = 0, disable FR");
    return nullptr;
  }

  auto face_data = std::make_shared<MtkCameraFaceMetadata>(
          (*foundItem)->facedata);

  // query tuning
  if (param.sensor_id == -1) {
    MyLogF("invalid sensor_id -1");
    return nullptr;
  }
  auto tuning_provider =
      std::make_shared<CaptureTuningProvider>(param.sensor_id);
  if (tuning_provider == nullptr) {
    MyLogF("cannot create CaptureTuningProvider");
    return nullptr;
  }

  auto tuning = tuning_provider->query<isp_frnvramgroup_Param>(
          param.hal_meta, NDD_STAGE);

  MyLogD("FR_RESERVED_2:%d, g_force_en:%d shutter ts:%lld fd ts%lld",
          tuning->FR_RESERVED_2, g_force_en, ts, face_data->timestamp);

  if (tuning->FR_RESERVED_2 > 0 || g_force_en > 0) {
    return std::make_shared<FaceRelight>(face_data, tuning);
  } else {
    return nullptr;
  }
}

// Implement of IFaceRelightContainer
std::unordered_map<MINT32, std::shared_ptr<IFaceRelight>> g_fr_map;
NSCam::SpinLock g_fr_map_lock;
#define CONTAINER_MAX_SIZE 10

MINT32 IFaceRelightContainer::push(std::shared_ptr<IFaceRelight> fr) {
  MINT32 key = 0;

  if (fr == nullptr) {
    MyLogF("the input is nullptr");
    return 0;
  }

  {
    std::lock_guard<NSCam::SpinLock> lock(g_fr_map_lock);
    auto ts = fr->timestamp();

    // check if already in g_fr_map
    auto it = g_fr_map.find(ts);
    if (it !=  g_fr_map.end()) {
      MyLogE("already exist: %d", ts);
    } else if (g_fr_map.size() > CONTAINER_MAX_SIZE) {
      MyLogE("size of g_fr_map exceeds 10");
    } else {
      g_fr_map.emplace(ts, fr);
      key = ts;
      MyLogD("success push fr with key: %d", key);
    }
  }

  if (key == 0) {
    MyLogF("fail to inset into the container");
  }

  return key;
}

MVOID IFaceRelightContainer::pop(MINT32 key,
        std::shared_ptr<IFaceRelight> &fr) {
  fr = nullptr;

  {
    std::lock_guard<NSCam::SpinLock> lock(g_fr_map_lock);
    // check if already in g_fr_map
    auto it = g_fr_map.find(key);
    if (it !=  g_fr_map.end()) {
      fr = it->second;
      g_fr_map.erase(it);
      MyLogD("success pop fr with key: %d", key);
    }
  }

  if (fr == nullptr) {
    MyLogF("fail to pop fr with key: %d", key);
  }
}

};  // namespace FR
};  // namespace NSCam
