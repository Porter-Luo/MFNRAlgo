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
 * MediaTek Inc. (C) 2018. All rights reserved.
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

#define LOG_TAG "MfllCore/Memc"

#include <core/inc/MfllUtilities.h>
#include <modules/memc/2.0/MfllMemc.h>

#include <mtkcam-core/feature/mfnr/MfllLog.h>
#include <mtkcam-core/feature/mfnr/MfllProperty.h>
#include <mtkcam-core/feature/featurePipe/CapturePerfCtrler.h>
#include <mtkcam-interfaces/utils/hw/IBssContainer.h>
#include <mtkcam-interfaces/utils/hw/IFDContainer.h>

//  NSCam::Utils::Properties::property_get_int32
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>

// CUSTOM (common)
#include <custom/debug_exif/dbg_exif_param.h>
#if (MFLL_MF_TAG_VERSION > 0)
using __namespace_mf(MFLL_MF_TAG_VERSION)::DEBUG_MF_TAG_T;
#endif

#include <deque>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#define MFLLMEMC_DUMP_PATH "/data/vendor/camera_dump/"
#define MFLLMEMC_DUMP_PARAM_FILENAME "memc-param.bin"
#define MFLLMEMC_DUMP_OUT_FILENAME "memc-out.bin"

#define __TRANS_FD_TO_NOR(value, max) \
  (((value * 2000) + (max / 2)) / max - 1000)
#define __TRANS_NOR_TO_ME(value, max) (((value + 1000) * max + 1000) / 2000)
#define __TRANS_FD_TO_ME(value, maxFD, maxME) \
  __TRANS_NOR_TO_ME(__TRANS_FD_TO_NOR(value, maxFD), maxME)

// using namespace NSCam;
using NSCam::IBssContainer;
using NSCam::IFDContainer;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureTuningProvider;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CapturePerfCtrler;
using NSCam::TuningUtils::eModule;
using NSCam::TuningUtils::IOdtUtils;

namespace mfll {

std::shared_ptr<IMfllMemc> IMfllMemc::createInstance() {
  return std::make_shared<MfllMemc>();
}

MfllMemc::MfllMemc()
    : m_widthMe(0),
      m_heightMe(0),
      m_widthMc(0),
      m_heightMc(0),
      m_mcThreadNum(MFLL_MC_THREAD_NUM),
      m_isUsingFullMc(0),
      m_isIgnoredMc(0),
      m_frameLevelConfidence(0),
      m_bldType(0),
      m_currIso(0),
      m_dump_uniqueKey(0),
      m_dump_requestNum(0),
      m_dump_framNum(0),
      m_pCore(NULL) {
  m_mfbll = IMfbll::createInstance(IDRV_MFBLL_OBJ_SW, MFBLL_FEATURE_ENUM::MFNR);
  if (MFLL_UNLIKELY(m_mfbll == NULL)) {
    mfllLogE("%s: create MTKMfbll failed", __FUNCTION__);
  }
  memset(&m_WorkingBufInfo, 0, sizeof(m_WorkingBufInfo));
}

MfllMemc::~MfllMemc() {
  if (MFLL_UNLIKELY(m_mfbll)) {
    m_mfbll->destroyInstance();
    m_mfbll = nullptr;
  }
}

enum MfllErr MfllMemc::init() {
  if (MFLL_UNLIKELY(m_widthMe == 0 || m_heightMe == 0)) {
    mfllLogE(
        "%s: init MTKMfbll needs information of the resolution of ME buffer",
        __FUNCTION__);
    return MfllErr_BadArgument;
  }

  IMFBLL_INIT_PARAM_STRUCT initParam;
  initParam.Proc1_imgW = static_cast<MUINT16>(m_widthMe);   // image width
  initParam.Proc1_imgH = static_cast<MUINT16>(m_heightMe);  // image height
  initParam.core_num = static_cast<MUINT32>(m_mcThreadNum);
  // initParam.Proc1_MPME      = 1;
  // initParam.Proc1_ConfMap   = 1;
  // initParam.Proc1_DS        = getMeDnRatio();
  // initParam.Proc_422        = 0;
  initParam.Proc1_DSUS_mode = m_pCore->isMemcDownscale();

  /* print init information */
  mfllLogD("%s: me size(%dx%d), core_num(%d), DSUS_mode(%d)", __FUNCTION__,
           initParam.Proc1_imgW, initParam.Proc1_imgH, initParam.core_num,
           initParam.Proc1_DSUS_mode);

  if (m_mfbll->MfbllInit(&initParam, NULL) != S_MFBLL_OK) {
    mfllLogE("%s: init MTKMfbll failed", __FUNCTION__);
    return MfllErr_UnexpectedError;
  }

  mfllLogD3("%s: init MEMC with MC threads num -> %d", __FUNCTION__,
            initParam.core_num);

  return MfllErr_Ok;
}

/******************************************************************************
 *
 ******************************************************************************/
enum MfllErr MfllMemc::getAlgorithmWorkBufferSize(size_t* size) {
  enum MfllErr err = MfllErr_Ok;

  // IMFBLL_GET_PROC_INFO_STRUCT info;
  IMFBLL_SET_PROC_INFO_STRUCT param;
  int width = 0, height = 0;
  m_pCore->getBlendFrameSize(width, height);
  param.Proc1_me_wpe_np1_mode = m_pCore->isHighResolution(MSize(width, height));

  auto ret = m_mfbll->MfbllFeatureCtrl(IMFBLL_FTCTRL_GET_PROC_INFO,
                                       &param,  // no need
                                       &m_WorkingBufInfo);

  if (MFLL_UNLIKELY(S_MFBLL_OK != ret)) {
    mfllLogE("%s: get MTKMfbll information failed", __FUNCTION__);
    return MfllErr_UnexpectedError;
  }

  *size = (size_t)m_WorkingBufInfo.Ext_mem_size;
  mfllLogD3("%s: MTKMfbll working buffer size = %zu", __FUNCTION__, *size);
  mfllLogD3("%s: MTKMfbll conf map size = %dx%d", __FUNCTION__,
            m_WorkingBufInfo.CofMap_width, m_WorkingBufInfo.CofMap_height);
  mfllLogD3("%s: MTKMfbll motion vec size = %dx%d", __FUNCTION__,
            m_WorkingBufInfo.MV_width, m_WorkingBufInfo.MV_height);
  mfllLogD3("%s: MTKMfbll warp map size = %dx%d", __FUNCTION__,
            m_WorkingBufInfo.WpeMap_width, m_WorkingBufInfo.WpeMap_height);
  return err;
}

enum MfllErr MfllMemc::getAlgorithmConfMapSize(MSize& size) {
  enum MfllErr err = MfllErr_Ok;

  if (m_WorkingBufInfo.CofMap_width <= 0 ||
      m_WorkingBufInfo.CofMap_height <= 0) {
    mfllLogE("%s: get cofmap size failed", __FUNCTION__);
    return MfllErr_UnexpectedError;
  }

  size = MSize(m_WorkingBufInfo.CofMap_width, m_WorkingBufInfo.CofMap_height);

  return err;
}

enum MfllErr MfllMemc::getAlgorithmMotionVecSize(MSize& size) {
  enum MfllErr err = MfllErr_Ok;

  if (m_WorkingBufInfo.MV_width <= 0 || m_WorkingBufInfo.MV_height <= 0) {
    mfllLogE("%s: get motion vector size failed", __FUNCTION__);
    return MfllErr_UnexpectedError;
  }

  size = MSize(m_WorkingBufInfo.MV_width, m_WorkingBufInfo.MV_height);

  return err;
}

enum MfllErr MfllMemc::getAlgorithmWarpMapSize(MSize& size) {
  enum MfllErr err = MfllErr_Ok;

  if (m_WorkingBufInfo.WpeMap_width <= 0 ||
      m_WorkingBufInfo.WpeMap_height <= 0) {
    mfllLogE("%s: get warping map size failed", __FUNCTION__);
    return MfllErr_UnexpectedError;
  }

  size = MSize(m_WorkingBufInfo.WpeMap_width, m_WorkingBufInfo.WpeMap_height);

  return err;
}

enum MfllErr MfllMemc::motionEstimation() {
  /* release soruce/destination of ME after motionEstimation() */
  typedef IMfllImageBuffer T;
  struct __ResourceHolder {
    std::shared_ptr<T>* a;
    std::shared_ptr<T>* b;
    __ResourceHolder(std::shared_ptr<T>* a, std::shared_ptr<T>* b)
        : a(a), b(b) {}
    ~__ResourceHolder() {
      *a = 0;
      *b = 0;
    }
  } __res_holder(&m_imgSrcMe, &m_imgRefMe);

  enum MfllErr err = MfllErr_Ok;
  if (MFLL_UNLIKELY(m_imgSrcMe.get() == NULL)) {
    mfllLogE("%s: cannot do ME due to no source image", __FUNCTION__);
    err = MfllErr_BadArgument;
  }
  if (MFLL_UNLIKELY(m_imgRefMe.get() == NULL)) {
    mfllLogE("%s: cannot do ME due to no destination image", __FUNCTION__);
    err = MfllErr_BadArgument;
  }
  if (MFLL_UNLIKELY(m_imgWorkingBuffer.get() == NULL)) {
    mfllLogE("%s: cannot do ME due to no working buffer", __FUNCTION__);
    err = MfllErr_BadArgument;
  }
  if (err != MfllErr_Ok)
    return err;

  {
    auto odt =
        NSCam::TuningUtils::IOdtUtils::getInstance(m_pCore->getSensorId());
    if (odt && odt->is_enable()) {
      NSCam::TuningUtils::mtk_tuning_cfg_info info;

      auto loadImage = [&](NSCam::TuningUtils::eModule port,
                           mcam::IImageBuffer* pOdtBuf,
                           std::string portname) -> bool {
        bool result = false;
        if (pOdtBuf == nullptr) {
          return result;
        }

        info = odt->get_cfg_info(port, NSIspTuning::EStage_SWME,
                                 m_dump_framNum + 1);
        if (info.error == NSCam::TuningUtils::kOK) {
          // Open file with info.file_path
          mfllLogD("Stage:%d Load %s from (%s)", NSIspTuning::EStage_SWME,
                   portname.c_str(), info.file_path.c_str());
          mcam::IImageBuffer* buf = pOdtBuf;
          buf->unlockBuf("MFLL_LOG_KEYWORD");
          if (!buf->loadFromFile(info.file_path.c_str())) {
            mfllLogW("Stage:%d Fail to load %s from (%s)",
                     NSIspTuning::EStage_SWME, portname.c_str(),
                     info.file_path.c_str());
          } else {
            result = true;
          }
          buf->lockBuf("MFLL_LOG_KEYWORD",
                       mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                           mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
                           mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE);
          buf->syncCache();
          return result;
        } else {
          mfllLogW("Odt get %s info failed(%d, %d)", portname.c_str(),
                   NSIspTuning::EStage_SWME, m_dump_framNum);
          return result;
        }
        return result;
      };

      if (m_imgSrcMe != nullptr) {
        if (!loadImage(NSCam::TuningUtils::eModule::kSWME_IN_BASE,
                       reinterpret_cast<mcam::IImageBuffer*>(
                           m_imgSrcMe.get()->getImageBuffer()),
                       "SWME_IN_BASE")) {
          mfllLogE("load SWME_IN_BASE fail, use original content");
        }
      }
      if (m_imgRefMe != nullptr) {
        if (!loadImage(NSCam::TuningUtils::eModule::kSWME_IN_REF,
                       reinterpret_cast<mcam::IImageBuffer*>(
                           m_imgRefMe.get()->getImageBuffer()),
                       "SWME_IN_REF")) {
          mfllLogE("load SWME_IN_REF fail, use original content");
        }
      }
    } else {
      mfllLogD("IOdtUtils is not enable");
    }
  }

  mfllLogD3("%s: is full size MC = %d", __FUNCTION__, m_isUsingFullMc);

  // Prepare ME param
  IMFBLL_SET_PROC_INFO_STRUCT param;
  if (fillMeSetProcParam(reinterpret_cast<void*>(&param),
                         sizeof(IMFBLL_SET_PROC_INFO_STRUCT)) == false) {
    mfllLogE("%s: fill ME set proc param fail!", __FUNCTION__);
  }

  if (MFLL_UNLIKELY(getForceMe(reinterpret_cast<void*>(&param),
                               sizeof(IMFBLL_SET_PROC_INFO_STRUCT)))) {
    mfllLogI("%s: force set Me param as manual setting", __FUNCTION__);
  }

/* update debug info */

// memc 2.0
#if (MFLL_MF_TAG_VERSION > 0)
  // m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_MEMC_MPME, 1);
  // m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_MEMC_CONFMAP,
  // 1);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_IN_WIDTH,
                          (uint32_t)param.Proc1_width);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_IN_HEIGHT,
                          (uint32_t)param.Proc1_height);
#endif

  /* print out information */
  mfllLogD3("%s:---------------------------", __FUNCTION__);
  mfllLogD3("%s: workbuf_addr=%p", __FUNCTION__, param.workbuf_addr);
  mfllLogD3("%s: buf_size=%d", __FUNCTION__, param.buf_size);
  mfllLogD3("%s: Proc1_base=%p", __FUNCTION__, param.Proc1_base);
  mfllLogD3("%s: Proc1_ref=%p", __FUNCTION__, param.Proc1_ref);
  mfllLogD3("%s: mc size %dx%d", __FUNCTION__, param.Proc1_width,
            param.Proc1_height);
  mfllLogD3("%s: me wpe image size %dx%d stride:%d, wpe_np1_mode:%d",
            __FUNCTION__, param.Proc1_me_wpe_image_width,
            param.Proc1_me_wpe_image_height, param.Proc1_me_wpe_stride,
            param.Proc1_me_wpe_np1_mode);
  mfllLogD3("%s: Bst_FDROI X0=%d, Y0=%d, X1=%d, Y1=%d", __FUNCTION__,
            param.Proc1_Bst_FDROI_X0, param.Proc1_Bst_FDROI_Y0,
            param.Proc1_Bst_FDROI_X1, param.Proc1_Bst_FDROI_Y1);
  mfllLogD3("%s: Ref_FDROI X0=%d, Y0=%d, X1=%d, Y1=%d", __FUNCTION__,
            param.Proc1_Ref_FDROI_X0, param.Proc1_Ref_FDROI_Y0,
            param.Proc1_Ref_FDROI_X1, param.Proc1_Ref_FDROI_Y1);
  mfllLogD3(
      "%s: Bst_LEYE X0=%d, X1=%d, Y0=%d, Y1=%d, UX=%d, UY=%d, XD=%d, DY=%d",
      __FUNCTION__, param.Proc1_Bst_LEYE_X0, param.Proc1_Bst_LEYE_X1,
      param.Proc1_Bst_LEYE_Y0, param.Proc1_Bst_LEYE_Y1, param.Proc1_Bst_LEYE_UX,
      param.Proc1_Bst_LEYE_UY, param.Proc1_Bst_LEYE_DX,
      param.Proc1_Bst_LEYE_DY);
  mfllLogD3(
      "%s: Bst_REYE X0=%d, X1=%d, Y0=%d, Y1=%d, UX=%d, UY=%d, XD=%d, DY=%d",
      __FUNCTION__, param.Proc1_Bst_REYE_X0, param.Proc1_Bst_REYE_X1,
      param.Proc1_Bst_REYE_Y0, param.Proc1_Bst_REYE_Y1, param.Proc1_Bst_REYE_UX,
      param.Proc1_Bst_REYE_UY, param.Proc1_Bst_REYE_DX,
      param.Proc1_Bst_REYE_DY);
  mfllLogD3(
      "%s: Ref_LEYE X0=%d, X1=%d, Y0=%d, Y1=%d, UX=%d, UY=%d, XD=%d, DY=%d",
      __FUNCTION__, param.Proc1_Ref_LEYE_X0, param.Proc1_Ref_LEYE_X1,
      param.Proc1_Ref_LEYE_Y0, param.Proc1_Ref_LEYE_Y1, param.Proc1_Ref_LEYE_UX,
      param.Proc1_Ref_LEYE_UY, param.Proc1_Ref_LEYE_DX,
      param.Proc1_Ref_LEYE_DY);
  mfllLogD3(
      "%s: Ref_REYE X0=%d, X1=%d, Y0=%d, Y1=%d, UX=%d, UY=%d, XD=%d, DY=%d",
      __FUNCTION__, param.Proc1_Ref_REYE_X0, param.Proc1_Ref_REYE_X1,
      param.Proc1_Ref_REYE_Y0, param.Proc1_Ref_REYE_Y1, param.Proc1_Ref_REYE_UX,
      param.Proc1_Ref_REYE_UY, param.Proc1_Ref_REYE_DX,
      param.Proc1_Ref_REYE_DY);

  mfllLogD3("%s: ImgFmt=%d", __FUNCTION__, param.Proc1_ImgFmt);
  mfllLogD3("%s: iBssOrgScore_base=%d", __FUNCTION__, param.iBssOrgScore_base);
  mfllLogD3("%s: iBssOrgScore_ref=%d", __FUNCTION__, param.iBssOrgScore_ref);
  mfllLogD3("%s: Proc_idx=%d", __FUNCTION__, param.Proc_idx);
  mfllLogD3("%s:---------------------------", __FUNCTION__);

  // dump binary
  auto dump2Binary = [this](MINT32 uniqueKey, MINT32 requestNum,
                            MINT32 frameNum, const char* buf, size_t size,
                            string fn) -> bool {
    if (mfll::MfllProperty::readProperty(mfll::Property_DumpYuv) != 1 &&
        mfll::MfllProperty::readProperty(mfll::Property_DumpSim) != 1)
      return false;

    char filepath[256] = {0};
    auto res = snprintf(filepath, sizeof(filepath) - 1,
             "%s/%09d-%04d-%04d-%s",
             MFLLMEMC_DUMP_PATH, uniqueKey, requestNum, frameNum, fn.c_str());
    if (res < 0) {
      mfllLogE("write filepath fail, skip dump");
      return false;
    }

    std::ofstream ofs(filepath, std::ofstream::binary);
    if (!ofs.is_open()) {
      mfllLogW("dump2Binary: open file(%s) fail", filepath);
      return false;
    }
    ofs.write(buf, size);
    ofs.close();
    return true;
  };

  dump2Binary(m_dump_uniqueKey, m_dump_requestNum, m_dump_framNum,
              (const char*)(&param), sizeof(struct IMFBLL_SET_PROC_INFO_STRUCT),
              MFLLMEMC_DUMP_PARAM_FILENAME);
  auto ret =
      m_mfbll->MfbllFeatureCtrl(IMFBLL_FTCTRL_SET_PROC_INFO, &param, NULL);
  if (MFLL_UNLIKELY(S_MFBLL_OK != ret)) {
    mfllLogE("%s: MTKMfbll set proc1 info fail, skip MC too", __FUNCTION__);
    m_isIgnoredMc = 1;
    return MfllErr_UnexpectedError;
  }

  IMFBLL_PROC1_OUT_STRUCT paramOut;

  if (MFLL_LIKELY(m_imgConfidenceMap.get())) {
    paramOut.pu1ConfMap = static_cast<MUINT8*>(m_imgConfidenceMap->getVa());
    paramOut.u4MapSize =
        static_cast<MUINT32>(m_imgConfidenceMap->getRealBufferSize());
  } else {
    mfllLogW("Confidence map is NULL, create one here.");
    auto _img = IMfllImageBuffer::createInstance("memc_conf");
    if (MFLL_UNLIKELY(_img == nullptr)) {
      mfllLogE("create IMfllImageBuffer instance failed");
      m_isIgnoredMc = 1;
      return MfllErr_UnexpectedError;
    }
    static const size_t _blockSize = 16;
#define __ALIGN(w, a) (((w + (a - 1)) / a) * a)
    _img->setResolution(
        __ALIGN(m_widthMe, (_blockSize >> 1)) / (_blockSize >> 1),
        __ALIGN(m_heightMe, (_blockSize >> 1)) / (_blockSize >> 1));
#undef __ALIGN
    _img->setImageFormat(ImageFormat_Raw8);
    _img->setAligned(1, 1);
    if (MFLL_UNLIKELY(_img->initBuffer() != MfllErr_Ok)) {
      mfllLogE("init confidence map image buffer failed");
      m_isIgnoredMc = 1;
      return MfllErr_UnexpectedError;
    }
    paramOut.pu1ConfMap = static_cast<MUINT8*>(_img->getVa());
    paramOut.u4MapSize = static_cast<MUINT32>(_img->getRealBufferSize());
  }

  mfllLogD3("%s: Confidence map: (addr, size)=(%p, %u)", __FUNCTION__,
            paramOut.pu1ConfMap, paramOut.u4MapSize);

  if (MFLL_LIKELY(m_imgWarpingMap.get())) {
    mcam::IImageBuffer* pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
        m_imgWarpingMap.get()->getImageBuffer());
    paramOut.pi4WpeMapX = static_cast<MINT32*>(
        reinterpret_cast<void*>(static_cast<int64_t>(pImgBuf->getBufVA(0))));
    paramOut.pi4WpeMapY = static_cast<MINT32*>(
        reinterpret_cast<void*>(static_cast<int64_t>(pImgBuf->getBufVA(1))));
    paramOut.u4WpeMapSize = static_cast<MUINT32>(pImgBuf->getBufSizeInBytes(0));

    mfllLogD3(
        "%s: Warping MapX:%p size:%zu MapY:%p size:%zu, u4WpeMapSize = %d",
        __FUNCTION__, paramOut.pi4WpeMapX, pImgBuf->getBufSizeInBytes(0),
        paramOut.pi4WpeMapY, pImgBuf->getBufSizeInBytes(1),
        paramOut.u4WpeMapSize);
  } else {
    mfllLogW("MotionCompensationMv is NULL, create one here.");
    auto _img = IMfllImageBuffer::createInstance("memc_mcmv");
    if (MFLL_UNLIKELY(_img == nullptr)) {
      mfllLogE("create IMfllImageBuffer instance failed");
      m_isIgnoredMc = 1;
      return MfllErr_UnexpectedError;
    }
    static const size_t _blockSize = 16;
#define __ALIGN(w, a) (((w + (a - 1)) / a) * a)
    _img->setResolution(
        __ALIGN((m_widthMe / 4) * 2 + 1, (_blockSize)) / (_blockSize >> 1),
        __ALIGN((m_heightMe / 4) * 2 + 1, (_blockSize)) / (_blockSize >> 1));
#undef __ALIGN
    _img->setImageFormat(ImageFormat_Warp_2Plane);
    _img->setAligned(2, 2);
    if (MFLL_UNLIKELY(_img->initBuffer() != MfllErr_Ok)) {
      mfllLogE("init MotionCompensationMv image buffer failed");
      m_isIgnoredMc = 1;
      return MfllErr_UnexpectedError;
    }

    mcam::IImageBuffer* pImgBuf =
        reinterpret_cast<mcam::IImageBuffer*>(_img.get()->getImageBuffer());
    paramOut.pi4WpeMapX = static_cast<MINT32*>(
        reinterpret_cast<void*>(static_cast<int64_t>(pImgBuf->getBufVA(0))));
    paramOut.pi4WpeMapY = static_cast<MINT32*>(
        reinterpret_cast<void*>(static_cast<int64_t>(pImgBuf->getBufVA(1))));
    paramOut.u4WpeMapSize = static_cast<MUINT32>(pImgBuf->getBufSizeInBytes(0));
    mfllLogD3(
        "%s: Warping MapX:%p size:%zu MapY:%p size:%zu, u4WpeMapSize = %d",
        __FUNCTION__, paramOut.pi4WpeMapX, pImgBuf->getBufSizeInBytes(0),
        paramOut.pi4WpeMapY, pImgBuf->getBufSizeInBytes(1),
        paramOut.u4WpeMapSize);
  }

// motion vector buffer
#if 1
  if (MFLL_LIKELY(m_imgMotionCompensationMv.get())) {
    mcam::IImageBuffer* pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
        m_imgMotionCompensationMv.get()->getImageBuffer());

    paramOut.pu1MV = static_cast<MUINT8*>(m_imgMotionCompensationMv->getVa());
    paramOut.u4MVSize =
        static_cast<MUINT32>(m_imgMotionCompensationMv->getRealBufferSize());
    mfllLogD3("%s: motion vector:%p size:%u", __FUNCTION__, paramOut.pu1MV,
              paramOut.u4MVSize);

  } else {
    mfllLogW("MotionCompensationMv is NULL, create one here.");
    auto _img = IMfllImageBuffer::createInstance("memc_mcmv");
    if (MFLL_UNLIKELY(_img == nullptr)) {
      mfllLogE("create IMfllImageBuffer instance failed");
      m_isIgnoredMc = 1;
      return MfllErr_UnexpectedError;
    }
    static const size_t _blockSize = 16;
#define __ALIGN(w, a) (((w + (a - 1)) / a) * a)
    _img->setResolution(
        __ALIGN((m_widthMe / 4) * 2 + 1, (_blockSize)) / (_blockSize >> 1),
        __ALIGN((m_heightMe / 4) * 2 + 1, (_blockSize)) / (_blockSize >> 1));
#undef __ALIGN
    _img->setImageFormat(ImageFormat_Warp_2Plane);
    _img->setAligned(2, 2);
    if (MFLL_UNLIKELY(_img->initBuffer() != MfllErr_Ok)) {
      mfllLogE("init MotionCompensationMv image buffer failed");
      m_isIgnoredMc = 1;
      return MfllErr_UnexpectedError;
    }

    paramOut.pu1MV = static_cast<MUINT8*>(m_imgMotionCompensationMv->getVa());
    paramOut.u4MVSize =
        static_cast<MUINT32>(m_imgMotionCompensationMv->getRealBufferSize());
    mfllLogD3("%s: motion vector:%p size:%u", __FUNCTION__, paramOut.pu1MV,
              paramOut.u4MVSize);
  }
#endif

  auto perf_ctrler = CapturePerfCtrler::createInstance("mfll",
          CapturePerfCtrler::kBoostCPU | CapturePerfCtrler::kBoostDRAM);
  perf_ctrler->perfBoost(15);
  ret = m_mfbll->MfbllMain(IMFBLL_PROC1, NULL, &paramOut);
  perf_ctrler->perfRelease();
  dump2Binary(m_dump_uniqueKey, m_dump_requestNum, m_dump_framNum,
              (const char*)(&paramOut), sizeof(IMFBLL_PROC1_OUT_STRUCT),
              MFLLMEMC_DUMP_OUT_FILENAME);
  if (MFLL_UNLIKELY(S_MFBLL_OK != ret)) {
    mfllLogE("%s: do ME failed", __FUNCTION__);
    m_isIgnoredMc = 1;
    return MfllErr_UnexpectedError;
  }

  {
    // NDD 2.0
    NSCam::TuningUtils::NddData data;
    NSCam::TuningUtils::INdd* ins = NSCam::TuningUtils::INdd::getInstance();
    NSCam::TuningUtils::eCategory category;
    std::deque<IMetadata*> vMetaHal = m_pCore->getMetaHal();
    if (m_dump_framNum + 1 >= vMetaHal.size()) {
      mfllLogE("index + 1:%d is > metasize:%zu. give up NDD",
               m_dump_framNum + 1, vMetaHal.size());
      return MfllErr_Ok;
    } else {
      mfllLogD3("dump use meta:%p",
                reinterpret_cast<void*>(vMetaHal[m_dump_framNum + 1]));
    }
    ins->query_ndd_info(*(vMetaHal[m_dump_framNum + 1]), category, data);

    data.stage = NSIspTuning::EStage_T::EStage_SWME;
    data.sensorId =
        static_cast<NSCam::TuningUtils::eSensorId>(m_pCore->getSensorId());

    NSCam::TuningUtils::eModule port = NSCam::TuningUtils::eModule::kIMGO;

    port = NSCam::TuningUtils::eModule::kSWME_PARAM;
    mfllLogD3(
        "NDD2.0:SWME PROC_INFO info, port(%d) feature(%d) ts(%d) Req(%d) "
        "Frame(%d) stage(%d)",
        port, data.feature, data.timestamp, data.requestNo, data.frameNo,
        data.stage);
    NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
             reinterpret_cast<void*>(&param),
             sizeof(IMFBLL_SET_PROC_INFO_STRUCT));

    port = NSCam::TuningUtils::eModule::kSWME_OUT;
    mfllLogD3(
        "NDD2.0:SWME proc out, port(%d) feature(%d) ts(%d) Req(%d) Frame(%d) "
        "stage(%d)",
        port, data.feature, data.timestamp, data.requestNo, data.frameNo,
        data.stage);
    NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
             reinterpret_cast<void*>(&paramOut),
             sizeof(IMFBLL_PROC1_OUT_STRUCT));

    port = NSCam::TuningUtils::eModule::kSWME_TUNING;
    mfllLogD3(
        "NDD2.0:SWME tuning, port(%d) feature(%d) ts(%d) Req(%d) "
        "Frame(%d) stage(%d)",
        port, data.feature, data.timestamp, data.requestNo, data.frameNo,
        data.stage);
    NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
             reinterpret_cast<void*>(m_dbParam.get()), sizeof(isp_swme_Param));
  }
  if (MFLL_LIKELY(m_imgWarpingMap.get())) {
    bool hasVal = false;
    mcam::IImageBuffer* pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
        m_imgWarpingMap.get()->getImageBuffer());
    for (int h = 0; h < pImgBuf->getImgSize().h && !hasVal; h++) {
      for (int w = 0; w < pImgBuf->getImgSize().w; w++) {
        MUINT8* x = reinterpret_cast<MUINT8*>(
            pImgBuf->getBufVA(0) + w + h * pImgBuf->getBufStridesInBytes(0));
        MUINT8* y = reinterpret_cast<MUINT8*>(
            pImgBuf->getBufVA(1) + w + h * pImgBuf->getBufStridesInBytes(0));
        if (*x != 0 || *y != 0) {
          hasVal = true;
          break;
        }
      }
    }
    CAT_LOGD("[CAT][MFNR] swme_out:%d", hasVal);
  }
  return MfllErr_Ok;
}

enum MfllErr MfllMemc::motionCompensation() {
  /* release soruce/destination of ME after motionCompensation() */
  typedef IMfllImageBuffer T;
  struct __ResourceHolder {
    std::shared_ptr<T>* a;
    std::shared_ptr<T>* b;
    std::shared_ptr<T>* c;
    __ResourceHolder(std::shared_ptr<T>* a,
                     std::shared_ptr<T>* b,
                     std::shared_ptr<T>* c)
        : a(a), b(b), c(c) {}
    ~__ResourceHolder() {
      *a = 0;
      *b = 0;
      *c = 0;
    }
  } __res_holder(&m_imgRefMc, &m_imgDstMc, &m_imgWorkingBuffer);

#if 1
  return MfllErr_NotSupported;
#else
  enum MfllErr err = MfllErr_Ok;
  /* Check if the MC should be ignored */
  if (isIgnoredMotionCompensation()) {
    mfllLogD3("%s: Ignored MC", __FUNCTION__);
    return MfllErr_Ok;
  }

  if (MFLL_UNLIKELY(m_imgDstMc.get() == NULL)) {
    mfllLogE("%s: cannot do MC due to no destination image", __FUNCTION__);
    err = MfllErr_BadArgument;
  }
  if (MFLL_UNLIKELY(m_imgRefMc.get() == NULL)) {
    mfllLogE("%s: cannot do MC due to no reference image", __FUNCTION__);
    err = MfllErr_BadArgument;
  }
  if (MFLL_UNLIKELY(err != MfllErr_Ok))
    return err;

  MFBLL_PROC2_OUT_STRUCT param = {
      .ImgFmt = PROC1_FMT_NV12,
      /* reference */
      .pbyInImg = reinterpret_cast<MUINT8*>(m_imgRefMc->getVa()),
      .i4InWidth = (MUINT32)m_imgRefMc->getAlignedWidth(),  // the buffer width
      .i4InHeight =
          (MUINT32)m_imgRefMc->getAlignedHeight(),  // the buffer height
      /* destination */
      .pbyOuImg = reinterpret_cast<MUINT8*>(m_imgDstMc->getVa()),
      .i4OuWidth = (MUINT32)m_imgDstMc->getWidth(),   // the image width
      .i4OuHeight = (MUINT32)m_imgDstMc->getHeight()  // the image height
  };

#if (MFLL_MF_TAG_VERSION > 0)
  /* update dbg info */
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_MEMC_INPUT_FORMAT,
      (uint32_t)PROC1_FMT_NV12);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_MEMC_OUTPUT_FORMAT,
      (uint32_t)param.ImgFmt);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_MEMC_WIDTH,
                          (uint32_t)param.i4OuWidth);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_MEMC_HEIGHT,
                          (uint32_t)param.i4OuHeight);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_MEMC_MCFULLSIZE,
                          (uint32_t)m_isUsingFullMc);
#endif

  mfllLogD3("%s: input size:  %dx%d", __FUNCTION__, param.i4InWidth,
            param.i4InHeight);
  mfllLogD3("%s: output size: %dx%d", __FUNCTION__, param.i4OuWidth,
            param.i4OuHeight);

  auto ret = m_mfbll->MfbllMain(IMFBLL_PROC2, NULL, &param);
  if (MFLL_UNLIKELY(S_MFBLL_OK != ret)) {
    mfllLogE("%s: do MC failed", __FUNCTION__);
    m_isIgnoredMc = 1;
    return MfllErr_UnexpectedError;
  }

  mfllLogD3("do MC ok!");

  return MfllErr_Ok;
#endif
}

bool MfllMemc::getForceMe(void* param_addr, size_t param_size) {
  if (param_size != sizeof(IMFBLL_SET_PROC_INFO_STRUCT)) {
    mfllLogE(
        "%s: invalid sizeof param, param_size:%zu, "
        "sizeof(IMFBLL_SET_PROC_INFO_STRUCT):%zu",
        __FUNCTION__, param_size, sizeof(IMFBLL_SET_PROC_INFO_STRUCT));
    return false;
  }

  int r = 0;
  bool isForceMeSetting = false;
  IMFBLL_SET_PROC_INFO_STRUCT* param =
      reinterpret_cast<IMFBLL_SET_PROC_INFO_STRUCT*>(param_addr);

  return isForceMeSetting;
}

bool MfllMemc::fillMeSetProcParam(void* param_addr, size_t param_size) {
  if (param_size != sizeof(IMFBLL_SET_PROC_INFO_STRUCT)) {
    mfllLogE(
        "%s: invalid sizeof param, param_size:%zu, "
        "sizeof(IMFBLL_SET_PROC_INFO_STRUCT):%zu",
        __FUNCTION__, param_size, sizeof(IMFBLL_SET_PROC_INFO_STRUCT));
    return false;
  }
  if (param_addr == nullptr) {
    mfllLogE("%s: ME param is null", __FUNCTION__);
    return false;
  }

  /* read param for data provider */
  IMFBLL_SET_PROC_INFO_STRUCT* param =
      reinterpret_cast<IMFBLL_SET_PROC_INFO_STRUCT*>(param_addr);

  // initialize
  {
    param->workbuf_addr =
        reinterpret_cast<MUINT8*>(m_imgWorkingBuffer->getVa());
    param->buf_size =
        static_cast<MUINT32>(m_imgWorkingBuffer->getRealBufferSize());
    param->Proc1_base = reinterpret_cast<MUINT8*>(m_imgSrcMe->getVa());
    param->Proc1_ref = reinterpret_cast<MUINT8*>(m_imgRefMe->getVa());
    param->Proc1_width =
        (MUINT32)m_imgSrcMe->getAlignedWidth();  // the buffer width
    param->Proc1_height =
        (MUINT32)m_imgSrcMe->getAlignedHeight();  // the buffer height
    param->Proc1_ImgFmt = IPROC1_FMT_Y;

    int width = 0, height = 0;
    m_pCore->getBlendFrameSize(width, height);
    param->Proc1_me_wpe_image_width = width;
    param->Proc1_me_wpe_image_height = height;
    param->Proc1_me_wpe_np1_mode =
        m_pCore->isHighResolution(MSize(width, height));
    param->Proc1_HG_info_en = 0;

    if (MFLL_LIKELY(m_imgWarpingMap.get())) {
      mcam::IImageBuffer* pImgBuf = reinterpret_cast<mcam::IImageBuffer*>(
          m_imgWarpingMap.get()->getImageBuffer());
      param->Proc1_me_wpe_stride = pImgBuf->getBufStridesInBytes(0);
    } else {
      mfllLogE("warping map is nullptr, should not happen");
    }
  }

  {
    std::shared_ptr<CaptureTuningProvider> tuning_provider =
        std::make_shared<CaptureTuningProvider>(m_pCore->getSensorId());

    std::deque<IMetadata*> vMetaHal = m_pCore->getMetaHal();
    if (m_dump_framNum >= vMetaHal.size()) {
      mfllLogE("index:%d is > metasize:%zu", m_dump_framNum, vMetaHal.size());
    } else {
      mfllLogD3("query DB use meta:%p",
                reinterpret_cast<void*>(vMetaHal[m_dump_framNum]));
    }

    m_dbParam = tuning_provider->query<isp_swme_Param>(
        vMetaHal[m_dump_framNum], NSIspTuning::EStage_T::EStage_SWME);
    m_dbParam->ME_RSV_4_1 = 700;
    param->pSWMENvram = m_dbParam.get();
    mfllLogD3("%s DB address:%p, version:%u", __FUNCTION__,
              reinterpret_cast<void*>(m_dbParam.get()), m_dbParam->ME_RSV_4_1);

    {
      auto bssReader = IBssContainer::createInstance(
          LOG_TAG, IBssContainer::eBssContainer_Opt_Read);
      auto bssData = bssReader->queryLock(m_dump_uniqueKey);

      if (bssData != nullptr && bssData->timestamps.size() > 0) {
        vector<int64_t> vecTs;
        for (size_t i = 0; i < MAX_FRAME_NUM && i < bssData->timestamps.size();
             i++)
          vecTs.push_back(bssData->timestamps[i]);
        vector<FD_DATATYPE*> fdData;
        mfllLogD("vecTs.size(%zu) bssData->fdData.size(%zu)",
          vecTs.size(), bssData->fdData.size());
        for (size_t i = 0; i < vecTs.size(); i++) {
          if (i < bssData->fdData.size())
            fdData.push_back(&(bssData->fdData[i]));
          else
            fdData.push_back(nullptr);
        }

        IBSS_OUTPUT_DATA& bssOut = bssData->bssOutputData;
        auto bstIdx = bssOut.originalOrder[0];
        auto refIdx = bssOut.originalOrder[m_dump_framNum + 1];

        mfllLogD3("%s: bstIdx=%d, refIdx=%d", __FUNCTION__, bstIdx, refIdx);

        MUINT32 face_count = 0;
        MUINT32 LEYE_X0 = 0;
        MUINT32 LEYE_X1 = 0;
        MUINT32 LEYE_Y0 = 0;
        MUINT32 LEYE_Y1 = 0;
        MUINT32 LEYE_UX = 0;
        MUINT32 LEYE_UY = 0;
        MUINT32 LEYE_DX = 0;
        MUINT32 LEYE_DY = 0;
        MUINT32 REYE_X0 = 0;
        MUINT32 REYE_X1 = 0;
        MUINT32 REYE_Y0 = 0;
        MUINT32 REYE_Y1 = 0;
        MUINT32 REYE_UX = 0;
        MUINT32 REYE_UY = 0;
        MUINT32 REYE_DX = 0;
        MUINT32 REYE_DY = 0;
        for (size_t i = 0; i < fdData.size(); i++) {
          if (fdData[i] == nullptr || fdData[i]->facedata.number_of_faces == 0)
            continue;
          CAT_LOGD("[CAT][MFNR] swme_fd:%d",
                   fdData[i]->facedata.number_of_faces);
          face_count++;
          LEYE_X0 += fdData[i]->facedata.leyex0[0];
          LEYE_X1 += fdData[i]->facedata.leyex1[0];
          LEYE_Y0 += fdData[i]->facedata.leyey0[0];
          LEYE_Y1 += fdData[i]->facedata.leyey1[0];
          LEYE_UX += fdData[i]->facedata.leyeux[0];
          LEYE_UY += fdData[i]->facedata.leyeuy[0];
          LEYE_DX += fdData[i]->facedata.leyedx[0];
          LEYE_DY += fdData[i]->facedata.leyedy[0];
          REYE_X0 += fdData[i]->facedata.reyex0[0];
          REYE_X1 += fdData[i]->facedata.reyex1[0];
          REYE_Y0 += fdData[i]->facedata.reyey0[0];
          REYE_Y1 += fdData[i]->facedata.reyey1[0];
          REYE_UX += fdData[i]->facedata.reyeux[0];
          REYE_UY += fdData[i]->facedata.reyeuy[0];
          REYE_DX += fdData[i]->facedata.reyedx[0];
          REYE_DY += fdData[i]->facedata.reyedy[0];
        }

        auto fdW = m_widthMe * getMeDnRatio();
        auto fdH = m_heightMe * getMeDnRatio();
        if (fdW > 0 && fdH > 0) {
          if (fdData[bstIdx] != nullptr &&
              fdData[bstIdx]->facedata.number_of_faces > 0) {
            param->Proc1_Bst_FDROI_X0 = (MUINT32)__TRANS_FD_TO_ME(
                fdData[bstIdx]->facedata.faces->rect[0], fdW, m_widthMc);
            param->Proc1_Bst_FDROI_Y0 = (MUINT32)__TRANS_FD_TO_ME(
                fdData[bstIdx]->facedata.faces->rect[1], fdH, m_heightMc);
            param->Proc1_Bst_FDROI_X1 = (MUINT32)__TRANS_FD_TO_ME(
                fdData[bstIdx]->facedata.faces->rect[2], fdW, m_widthMc);
            param->Proc1_Bst_FDROI_Y1 = (MUINT32)__TRANS_FD_TO_ME(
                fdData[bstIdx]->facedata.faces->rect[3], fdH, m_heightMc);
            //
            param->Proc1_Bst_LEYE_X0 = (MUINT32)__TRANS_FD_TO_ME(
                fdData[bstIdx]->facedata.leyex0[0], fdW, m_widthMc);
            param->Proc1_Bst_LEYE_X1 = (MUINT32)__TRANS_FD_TO_ME(
                fdData[bstIdx]->facedata.leyex1[0], fdW, m_widthMc);
            param->Proc1_Bst_LEYE_Y0 = (MUINT32)__TRANS_FD_TO_ME(
                fdData[bstIdx]->facedata.leyey0[0], fdH, m_heightMc);
            param->Proc1_Bst_LEYE_Y1 = (MUINT32)__TRANS_FD_TO_ME(
                fdData[bstIdx]->facedata.leyey1[0], fdH, m_heightMc);
            param->Proc1_Bst_LEYE_UX = (MUINT32)__TRANS_FD_TO_ME(
                fdData[bstIdx]->facedata.leyeux[0], fdW, m_widthMc);
            param->Proc1_Bst_LEYE_UY = (MUINT32)__TRANS_FD_TO_ME(
                fdData[bstIdx]->facedata.leyeuy[0], fdH, m_heightMc);
            param->Proc1_Bst_LEYE_DX = (MUINT32)__TRANS_FD_TO_ME(
                fdData[bstIdx]->facedata.leyedx[0], fdW, m_widthMc);
            param->Proc1_Bst_LEYE_DY = (MUINT32)__TRANS_FD_TO_ME(
                fdData[bstIdx]->facedata.leyedy[0], fdH, m_heightMc);
            param->Proc1_Bst_REYE_X0 = (MUINT32)__TRANS_FD_TO_ME(
                fdData[bstIdx]->facedata.reyex0[0], fdW, m_widthMc);
            param->Proc1_Bst_REYE_X1 = (MUINT32)__TRANS_FD_TO_ME(
                fdData[bstIdx]->facedata.reyex1[0], fdW, m_widthMc);
            param->Proc1_Bst_REYE_Y0 = (MUINT32)__TRANS_FD_TO_ME(
                fdData[bstIdx]->facedata.reyey0[0], fdH, m_heightMc);
            param->Proc1_Bst_REYE_Y1 = (MUINT32)__TRANS_FD_TO_ME(
                fdData[bstIdx]->facedata.reyey1[0], fdH, m_heightMc);
            param->Proc1_Bst_REYE_UX = (MUINT32)__TRANS_FD_TO_ME(
                fdData[bstIdx]->facedata.reyeux[0], fdW, m_widthMc);
            param->Proc1_Bst_REYE_UY = (MUINT32)__TRANS_FD_TO_ME(
                fdData[bstIdx]->facedata.reyeuy[0], fdH, m_heightMc);
            param->Proc1_Bst_REYE_DX = (MUINT32)__TRANS_FD_TO_ME(
                fdData[bstIdx]->facedata.reyedx[0], fdW, m_widthMc);
            param->Proc1_Bst_REYE_DY = (MUINT32)__TRANS_FD_TO_ME(
                fdData[bstIdx]->facedata.reyedy[0], fdH, m_heightMc);
          } else if (fdData[bstIdx] == nullptr && face_count > 0) {
            param->Proc1_Bst_LEYE_X0 = (MUINT32)__TRANS_FD_TO_ME(
                (LEYE_X0 / face_count), fdW, m_widthMc);
            param->Proc1_Bst_LEYE_X1 = (MUINT32)__TRANS_FD_TO_ME(
                (LEYE_X1 / face_count), fdW, m_widthMc);
            param->Proc1_Bst_LEYE_Y0 = (MUINT32)__TRANS_FD_TO_ME(
                (LEYE_Y0 / face_count), fdH, m_heightMc);
            param->Proc1_Bst_LEYE_Y1 = (MUINT32)__TRANS_FD_TO_ME(
                (LEYE_Y1 / face_count), fdH, m_heightMc);
            param->Proc1_Bst_LEYE_UX = (MUINT32)__TRANS_FD_TO_ME(
                (LEYE_UX / face_count), fdW, m_widthMc);
            param->Proc1_Bst_LEYE_UY = (MUINT32)__TRANS_FD_TO_ME(
                (LEYE_UY / face_count), fdH, m_heightMc);
            param->Proc1_Bst_LEYE_DX = (MUINT32)__TRANS_FD_TO_ME(
                (LEYE_DX / face_count), fdW, m_widthMc);
            param->Proc1_Bst_LEYE_DY = (MUINT32)__TRANS_FD_TO_ME(
                (LEYE_DY / face_count), fdH, m_heightMc);
            param->Proc1_Bst_REYE_X0 = (MUINT32)__TRANS_FD_TO_ME(
                (REYE_X0 / face_count), fdW, m_widthMc);
            param->Proc1_Bst_REYE_X1 = (MUINT32)__TRANS_FD_TO_ME(
                (REYE_X1 / face_count), fdW, m_widthMc);
            param->Proc1_Bst_REYE_Y0 = (MUINT32)__TRANS_FD_TO_ME(
                (REYE_Y0 / face_count), fdH, m_heightMc);
            param->Proc1_Bst_REYE_Y1 = (MUINT32)__TRANS_FD_TO_ME(
                (REYE_Y1 / face_count), fdH, m_heightMc);
            param->Proc1_Bst_REYE_UX = (MUINT32)__TRANS_FD_TO_ME(
                (REYE_UX / face_count), fdW, m_widthMc);
            param->Proc1_Bst_REYE_UY = (MUINT32)__TRANS_FD_TO_ME(
                (REYE_UY / face_count), fdH, m_heightMc);
            param->Proc1_Bst_REYE_DX = (MUINT32)__TRANS_FD_TO_ME(
                (REYE_DX / face_count), fdW, m_widthMc);
            param->Proc1_Bst_REYE_DY = (MUINT32)__TRANS_FD_TO_ME(
                (REYE_DY / face_count), fdH, m_heightMc);
          }
          //
          if (fdData[refIdx] != nullptr &&
              fdData[refIdx]->facedata.number_of_faces > 0) {
            param->Proc1_Ref_FDROI_X0 = (MUINT32)__TRANS_FD_TO_ME(
                fdData[refIdx]->facedata.faces->rect[0], fdW, m_widthMc);
            param->Proc1_Ref_FDROI_Y0 = (MUINT32)__TRANS_FD_TO_ME(
                fdData[refIdx]->facedata.faces->rect[1], fdH, m_heightMc);
            param->Proc1_Ref_FDROI_X1 = (MUINT32)__TRANS_FD_TO_ME(
                fdData[refIdx]->facedata.faces->rect[2], fdW, m_widthMc);
            param->Proc1_Ref_FDROI_Y1 = (MUINT32)__TRANS_FD_TO_ME(
                fdData[refIdx]->facedata.faces->rect[3], fdH, m_heightMc);
            //
            param->Proc1_Ref_LEYE_X0 = (MUINT32)__TRANS_FD_TO_ME(
                fdData[refIdx]->facedata.leyex0[0], fdW, m_widthMc);
            param->Proc1_Ref_LEYE_X1 = (MUINT32)__TRANS_FD_TO_ME(
                fdData[refIdx]->facedata.leyex1[0], fdW, m_widthMc);
            param->Proc1_Ref_LEYE_Y0 = (MUINT32)__TRANS_FD_TO_ME(
                fdData[refIdx]->facedata.leyey0[0], fdH, m_heightMc);
            param->Proc1_Ref_LEYE_Y1 = (MUINT32)__TRANS_FD_TO_ME(
                fdData[refIdx]->facedata.leyey1[0], fdH, m_heightMc);
            param->Proc1_Ref_LEYE_UX = (MUINT32)__TRANS_FD_TO_ME(
                fdData[refIdx]->facedata.leyeux[0], fdW, m_widthMc);
            param->Proc1_Ref_LEYE_UY = (MUINT32)__TRANS_FD_TO_ME(
                fdData[refIdx]->facedata.leyeuy[0], fdH, m_heightMc);
            param->Proc1_Ref_LEYE_DX = (MUINT32)__TRANS_FD_TO_ME(
                fdData[refIdx]->facedata.leyedx[0], fdW, m_widthMc);
            param->Proc1_Ref_LEYE_DY = (MUINT32)__TRANS_FD_TO_ME(
                fdData[refIdx]->facedata.leyedy[0], fdH, m_heightMc);
            param->Proc1_Ref_REYE_X0 = (MUINT32)__TRANS_FD_TO_ME(
                fdData[refIdx]->facedata.reyex0[0], fdW, m_widthMc);
            param->Proc1_Ref_REYE_X1 = (MUINT32)__TRANS_FD_TO_ME(
                fdData[refIdx]->facedata.reyex1[0], fdW, m_widthMc);
            param->Proc1_Ref_REYE_Y0 = (MUINT32)__TRANS_FD_TO_ME(
                fdData[refIdx]->facedata.reyey0[0], fdH, m_heightMc);
            param->Proc1_Ref_REYE_Y1 = (MUINT32)__TRANS_FD_TO_ME(
                fdData[refIdx]->facedata.reyey1[0], fdH, m_heightMc);
            param->Proc1_Ref_REYE_UX = (MUINT32)__TRANS_FD_TO_ME(
                fdData[refIdx]->facedata.reyeux[0], fdW, m_widthMc);
            param->Proc1_Ref_REYE_UY = (MUINT32)__TRANS_FD_TO_ME(
                fdData[refIdx]->facedata.reyeuy[0], fdH, m_heightMc);
            param->Proc1_Ref_REYE_DX = (MUINT32)__TRANS_FD_TO_ME(
                fdData[refIdx]->facedata.reyedx[0], fdW, m_widthMc);
            param->Proc1_Ref_REYE_DY = (MUINT32)__TRANS_FD_TO_ME(
                fdData[refIdx]->facedata.reyedy[0], fdH, m_heightMc);
          } else if (fdData[refIdx] == nullptr && face_count > 0) {
            param->Proc1_Ref_LEYE_X0 = (MUINT32)__TRANS_FD_TO_ME(
                (LEYE_X0 / face_count), fdW, m_widthMc);
            param->Proc1_Ref_LEYE_X1 = (MUINT32)__TRANS_FD_TO_ME(
                (LEYE_X1 / face_count), fdW, m_widthMc);
            param->Proc1_Ref_LEYE_Y0 = (MUINT32)__TRANS_FD_TO_ME(
                (LEYE_Y0 / face_count), fdH, m_heightMc);
            param->Proc1_Ref_LEYE_Y1 = (MUINT32)__TRANS_FD_TO_ME(
                (LEYE_Y1 / face_count), fdH, m_heightMc);
            param->Proc1_Ref_LEYE_UX = (MUINT32)__TRANS_FD_TO_ME(
                (LEYE_UX / face_count), fdW, m_widthMc);
            param->Proc1_Ref_LEYE_UY = (MUINT32)__TRANS_FD_TO_ME(
                (LEYE_UY / face_count), fdH, m_heightMc);
            param->Proc1_Ref_LEYE_DX = (MUINT32)__TRANS_FD_TO_ME(
                (LEYE_DX / face_count), fdW, m_widthMc);
            param->Proc1_Ref_LEYE_DY = (MUINT32)__TRANS_FD_TO_ME(
                (LEYE_DY / face_count), fdH, m_heightMc);
            param->Proc1_Ref_REYE_X0 = (MUINT32)__TRANS_FD_TO_ME(
                (REYE_X0 / face_count), fdW, m_widthMc);
            param->Proc1_Ref_REYE_X1 = (MUINT32)__TRANS_FD_TO_ME(
                (REYE_X1 / face_count), fdW, m_widthMc);
            param->Proc1_Ref_REYE_Y0 = (MUINT32)__TRANS_FD_TO_ME(
                (REYE_Y0 / face_count), fdH, m_heightMc);
            param->Proc1_Ref_REYE_Y1 = (MUINT32)__TRANS_FD_TO_ME(
                (REYE_Y1 / face_count), fdH, m_heightMc);
            param->Proc1_Ref_REYE_UX = (MUINT32)__TRANS_FD_TO_ME(
                (REYE_UX / face_count), fdW, m_widthMc);
            param->Proc1_Ref_REYE_UY = (MUINT32)__TRANS_FD_TO_ME(
                (REYE_UY / face_count), fdH, m_heightMc);
            param->Proc1_Ref_REYE_DX = (MUINT32)__TRANS_FD_TO_ME(
                (REYE_DX / face_count), fdW, m_widthMc);
            param->Proc1_Ref_REYE_DY = (MUINT32)__TRANS_FD_TO_ME(
                (REYE_DY / face_count), fdH, m_heightMc);
          }
        }
        param->iBssOrgScore_base = (MUINT32)bssOut.final_score[bstIdx];
        param->iBssOrgScore_ref = (MUINT32)bssOut.final_score[refIdx];
        bssReader->queryUnlock(bssData);
      } else if (bssData != nullptr) {
        bssReader->queryUnlock(bssData);
        mfllLogE("%s: get BSS info(%d) but is empty",
            __FUNCTION__, m_dump_uniqueKey);
      } else {
        mfllLogE("%s: BSS info(%d) is not found",
            __FUNCTION__, m_dump_uniqueKey);
      }
    }

    param->Proc1_ImgFmt = IPROC1_FMT_Y;
    param->Proc_idx = (MUINT8)m_dump_framNum;

#if 0
    // For On-line device tuning, re-load me params
    if (mfll::MfllProperty::readProperty(mfll::Property_LoadMeParam, 0) == 1) {
      mfllLogI("%s: ME param re-load", __FUNCTION__);

#define REPLACE_ME_PARAM_FROM_PROPERTY(var)                           \
  do {                                                                \
    string propString =                                               \
        string(mfll::PropertyString[mfll::Property_LoadMeParam]);     \
    propString += "." + string(#var);                                 \
    param->var = static_cast<decltype(param->var)>(                   \
        NSCam::Utils::Properties::property_get_int32(                 \
            propString.c_str(), static_cast<int32_t>(param->var)));   \
    mfllLogI("%s: reload, %s = %u", __FUNCTION__, propString.c_str(), \
             static_cast<MUINT32>(param->var));                       \
  } while (0)

    REPLACE_ME_PARAM_FROM_PROPERTY(Proc1_bad_range);
    REPLACE_ME_PARAM_FROM_PROPERTY(Proc1_bad_TH);
    REPLACE_ME_PARAM_FROM_PROPERTY(Proc1_noise_level);
    REPLACE_ME_PARAM_FROM_PROPERTY(Proc1_me_large_mv_thd);
    REPLACE_ME_PARAM_FROM_PROPERTY(Proc1_me_large_mv_SAD_thd);
    REPLACE_ME_PARAM_FROM_PROPERTY(Proc1_me_large_mv_ratio);
    REPLACE_ME_PARAM_FROM_PROPERTY(Proc1_me_large_mv_txtr_en);
    REPLACE_ME_PARAM_FROM_PROPERTY(Proc1_me_large_mv_txtr_wei);
    REPLACE_ME_PARAM_FROM_PROPERTY(Proc1_me_large_mv_txtr_thd);
    REPLACE_ME_PARAM_FROM_PROPERTY(Proc1_me_refine_en);
    REPLACE_ME_PARAM_FROM_PROPERTY(Proc1_me_refine_mv_ratio);
    REPLACE_ME_PARAM_FROM_PROPERTY(Proc1_me_refine_face_ratio_ThL);
    REPLACE_ME_PARAM_FROM_PROPERTY(Proc1_me_refine_face_ratio_ThH);
    REPLACE_ME_PARAM_FROM_PROPERTY(Proc1_me_refine_full_ratio_ThL);
    REPLACE_ME_PARAM_FROM_PROPERTY(Proc1_me_refine_full_ratio_ThH);
    REPLACE_ME_PARAM_FROM_PROPERTY(Proc1_me_refine_edge_ccl_Th0);
    REPLACE_ME_PARAM_FROM_PROPERTY(Proc1_me_refine_edge_ccl_Th1);
    REPLACE_ME_PARAM_FROM_PROPERTY(Proc1_me_refine_edge_cclnum_Th);
    REPLACE_ME_PARAM_FROM_PROPERTY(Proc1_me_refine_edge_FDAreaThL);
    REPLACE_ME_PARAM_FROM_PROPERTY(Proc1_me_refine_edge_FDAreaThH);
    REPLACE_ME_PARAM_FROM_PROPERTY(Proc1_me_lcl_deconf_en);
    REPLACE_ME_PARAM_FROM_PROPERTY(Proc1_me_lcl_deconf_noise_lv);
    REPLACE_ME_PARAM_FROM_PROPERTY(Proc1_me_lcl_deconf_bg_bss_ratio);
    REPLACE_ME_PARAM_FROM_PROPERTY(Proc1_me_lcl_deconf_fd_bss_ratio);
    REPLACE_ME_PARAM_FROM_PROPERTY(Proc1_me_lcl_deconf_dltvar_en);
    REPLACE_ME_PARAM_FROM_PROPERTY(Noise_lvl);
    REPLACE_ME_PARAM_FROM_PROPERTY(Proc1_me_blink_eye_en);

#undef REPLACE_ME_PARAM_FROM_PROPERTY
    }
#endif
  }

  {
    auto odt =
        NSCam::TuningUtils::IOdtUtils::getInstance(m_pCore->getSensorId());
    if (odt && odt->is_enable()) {
      auto readFromBinary = [this](const char* filepath, char* buf,
                                   size_t size) -> bool {
        std::ifstream ifs(filepath, std::ofstream::binary);
        if (!ifs.is_open()) {
          mfllLogW("readFromBinary: open file(%s) fail", filepath);
          return false;
        }

        // get length of file:
        ifs.seekg(0, ifs.end);
        int length = ifs.tellg();
        ifs.seekg(0, ifs.beg);

        if (length != size) {
          mfllLogE("readFromBinary: (%s) file size(%d) != FD Size(%zu)",
                   filepath, length, size);
          return false;
        }

        ifs.read(buf, size);
        ifs.close();
        return true;
      };

      /* ODT SWME_PARAM */
      NSCam::TuningUtils::mtk_tuning_cfg_info info;
      eModule port = eModule::kSWME_PARAM;
      info =
          odt->get_cfg_info(port, NSIspTuning::EStage_SWME, m_dump_framNum + 1);
      if (info.error == NSCam::TuningUtils::kOK) {
        // Open file with info.file_path
        mfllLogD("%s: Stage:%d Load SWME_PARAM from (%s)", __FUNCTION__,
                 NSIspTuning::EStage_SWME, info.file_path.c_str());

        if (!readFromBinary(info.file_path.c_str(),
                            reinterpret_cast<char*>(param),
                            sizeof(IMFBLL_SET_PROC_INFO_STRUCT))) {
          mfllLogW("%s:Stage:%d Fail to load SWME_PARAM from (%s)",
                   __FUNCTION__, NSIspTuning::EStage_SWME,
                   info.file_path.c_str());
        } else {
          param->pSWMENvram = m_dbParam.get();
          param->workbuf_addr =
              reinterpret_cast<MUINT8*>(m_imgWorkingBuffer->getVa());
          param->Proc1_base = reinterpret_cast<MUINT8*>(m_imgSrcMe->getVa());
          param->Proc1_ref = reinterpret_cast<MUINT8*>(m_imgRefMe->getVa());
          mfllLogD(
              "%s: here reset buf address, workbuf_addr=%p, base:%p, ref:%p",
              __FUNCTION__, param->workbuf_addr, param->Proc1_base,
              param->Proc1_ref);
        }
      } else {
        mfllLogW("%s: Odt get SWME_PARAM info failed(%d, %d)", __FUNCTION__,
                 NSIspTuning::EStage_SWME, m_dump_framNum);
      }
      /* ODT SWME_TUNING */
      port = NSCam::TuningUtils::eModule::kSWME_TUNING;
      info =
          odt->get_cfg_info(port, NSIspTuning::EStage_SWME, m_dump_framNum + 1);
      if (info.error == NSCam::TuningUtils::kOK) {
        // Open file with info.file_path
        mfllLogD("%s: Stage:%d Load SWME_TUNING from (%s)", __FUNCTION__,
                 NSIspTuning::EStage_SWME, info.file_path.c_str());

        if (!readFromBinary(info.file_path.c_str(),
                            reinterpret_cast<char*>(m_dbParam.get()),
                            sizeof(isp_swme_Param))) {
          mfllLogW("%s: Stage:%d Fail to load SWME_TUNING from (%s)",
                   __FUNCTION__, NSIspTuning::EStage_SWME,
                   info.file_path.c_str());
        }

      } else {
        mfllLogW("%s: Odt get SWME_TUNING info failed(%d, %d)", __FUNCTION__,
                 NSIspTuning::EStage_SWME, m_dump_framNum);
      }
    } else {
      mfllLogD("IOdtUtils is not enable");
    }
  }

  updateMeExif();

  mfllLogD3("%s: currISO=%d, BldType=%d", __FUNCTION__, m_currIso, m_bldType);

  return true;
}

void MfllMemc::updateMeExif() {
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MPME_GENERAL,
      m_dbParam->ME_NOISE_LEVEL | m_dbParam->ME_MPME_SRH_RNG << 8 |
          m_dbParam->ME_MPME_SAD_COR << 16 | m_dbParam->ME_MPME_VAR_COR << 24);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MPME_GMV_1,
                          m_dbParam->ME_MPME_GMV_RTO_TH1 |
                              m_dbParam->ME_MPME_GMV_CNT_TH1 << 8 |
                              m_dbParam->ME_MPME_GMV_RTO_TH2 << 16 |
                              m_dbParam->ME_MPME_GMV_CNT_TH2 << 24);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MPME_GMV_2,
      m_dbParam->ME_MPME_GMV_RTO_TH3 | m_dbParam->ME_MPME_GMV_CNT_TH3 << 8);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MPME_CAND_1,
                          m_dbParam->ME_MPME_CAND_ZERO_PNLTY |
                              m_dbParam->ME_MPME_CAND_GMV_PNLTY << 8 |
                              m_dbParam->ME_MPME_CAND_TMPR_PNLTY << 16);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MPME_CAND_2,
                          m_dbParam->ME_MPME_CAND_RAND_INT_PNLTY |
                              m_dbParam->ME_MPME_CAND_RAND_SUB_PNLTY << 8);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MPME_CAND_3,
                          m_dbParam->ME_MPME_CAND_BG_GMV_PNLTY_GAIN |
                              m_dbParam->ME_MPME_CAND_BG_GMV_PNLTY_CLIP << 8 |
                              m_dbParam->ME_MPME_CAND_FG_GMV_PNLTY_GAIN << 16 |
                              m_dbParam->ME_MPME_CAND_FG_GMV_PNLTY_CLIP << 24);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MPME_CAND_4,
      m_dbParam->ME_MPME_CAND_INT_SMTH_PNLTY_VAR_H_TH |
          m_dbParam->ME_MPME_CAND_INT_SMTH_PNLTY_VAR_V_TH << 8 |
          m_dbParam->ME_MPME_CAND_INT_SMTH_PNLTY_GAIN_MAX << 16 |
          m_dbParam->ME_MPME_CAND_INT_SMTH_PNLTY_CLIP << 24);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MPME_CAND_5,
                          m_dbParam->ME_MPME_CAND_SUB_SMTH_PNLTY_GAIN |
                              m_dbParam->ME_MPME_CAND_SUB_SMTH_PNLTY_CLIP << 8);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MVEP_GENERAL,
                          m_dbParam->ME_MVEP_BLK_WD);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MVEP_MVBLD,
      m_dbParam->ME_MVEP_MVBLD_MODE | m_dbParam->ME_MVEP_MVBLD_ERR_OFST << 8);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MVEP_CJDET_1,
                          m_dbParam->ME_MVEP_CJDET_TH1_A |
                              m_dbParam->ME_MVEP_CJDET_TH2_A << 8 |
                              m_dbParam->ME_MVEP_CJDET_MAX_A << 16 |
                              m_dbParam->ME_MVEP_CJDET_TH1_B << 24);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MVEP_CJDET_2,
                          m_dbParam->ME_MVEP_CJDET_TH2_B |
                              m_dbParam->ME_MVEP_CJDET_MAX_B << 8 |
                              m_dbParam->ME_MVEP_CJDET_TH1_C << 16 |
                              m_dbParam->ME_MVEP_CJDET_TH2_C << 24);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MVEP_CJDET_3,
                          m_dbParam->ME_MVEP_CJDET_MAX_C);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MVEP_RVDET_1,
                          m_dbParam->ME_MVEP_RVDET_TH1_A |
                              m_dbParam->ME_MVEP_RVDET_TH2_A << 8 |
                              m_dbParam->ME_MVEP_RVDET_MAX_A << 16 |
                              m_dbParam->ME_MVEP_RVDET_MIN_A << 24);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MVEP_RVDET_2,
                          m_dbParam->ME_MVEP_RVDET_TH1_B |
                              m_dbParam->ME_MVEP_RVDET_TH2_B << 8 |
                              m_dbParam->ME_MVEP_RVDET_MAX_B << 16 |
                              m_dbParam->ME_MVEP_RVDET_MIN_B << 24);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MVEP_RVDET_3,
                          m_dbParam->ME_MVEP_RVDET_TH1_C |
                              m_dbParam->ME_MVEP_RVDET_TH2_C << 8 |
                              m_dbParam->ME_MVEP_RVDET_MAX_C << 16 |
                              m_dbParam->ME_MVEP_RVDET_MIN_C << 24);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MVEP_SKDET_1,
                          m_dbParam->ME_MVEP_SKDET_TH1_A |
                              m_dbParam->ME_MVEP_SKDET_TH2_A << 8 |
                              m_dbParam->ME_MVEP_SKDET_MAX_A << 16 |
                              m_dbParam->ME_MVEP_SKDET_TH1_B << 24);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MVEP_SKDET_2,
                          m_dbParam->ME_MVEP_SKDET_TH2_B |
                              m_dbParam->ME_MVEP_SKDET_MAX_B << 8 |
                              m_dbParam->ME_MVEP_SKDET_TH1_C << 16 |
                              m_dbParam->ME_MVEP_SKDET_TH2_C << 24);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MVEP_SKDET_3,
                          m_dbParam->ME_MVEP_SKDET_MAX_C);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_CONF_MVIDX_1,
                          m_dbParam->ME_CONF_MVIDX_DX_TH |
                              m_dbParam->ME_CONF_MVIDX_DY_TH << 8 |
                              m_dbParam->ME_CONF_MVIDX_DIV << 16 |
                              m_dbParam->ME_CONF_MVIDX_COR << 24);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_CONF_MVIDX_2,
                          m_dbParam->ME_CONF_MVIDX_MAX);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_CONF_SADIDX_1,
                          m_dbParam->ME_CONF_SADIDX_RS |
                              m_dbParam->ME_CONF_SADIDX_COR << 8 |
                              m_dbParam->ME_CONF_SADIDX_MAX << 16);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_CONF_VARIDX_1,
                          m_dbParam->ME_CONF_VARIDX_RS |
                              m_dbParam->ME_CONF_VARIDX_COR << 8 |
                              m_dbParam->ME_CONF_VARIDX_MAX << 16);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_CONF_DCIDX_1,
                          m_dbParam->ME_CONF_DCIDX_RS |
                              m_dbParam->ME_CONF_DCIDX_COR << 8 |
                              m_dbParam->ME_CONF_DCIDX_MAX << 16);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_CONF_FLT,
                          m_dbParam->ME_CONF_FLT_OUTLIER_IDX_TH |
                              m_dbParam->ME_CONF_FLT_SMTH_DT_MAX1 << 8 |
                              m_dbParam->ME_CONF_FLT_SMTH_DT_MAX2 << 16);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_CONF_ISM,
                          m_dbParam->ME_CONF_ISM_MAX |
                              m_dbParam->ME_CONF_ISM_TH1 << 8 |
                              m_dbParam->ME_CONF_ISM_TH2 << 16);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_CONF_MVIDX_SMCTP_1,
      m_dbParam->ME_CONF_MVIDX_SMCTP_DC_COR |
          m_dbParam->ME_CONF_MVIDX_SMCTP_DC_RS << 8 |
          m_dbParam->ME_CONF_MVIDX_SMCTP_DC_MAX << 16 |
          m_dbParam->ME_CONF_MVIDX_SMCTP_DC_GAIN << 24);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_CONF_MVIDX_SMCTP_2,
      m_dbParam->ME_CONF_MVIDX_SMCTP_VAR_TH1 |
          m_dbParam->ME_CONF_MVIDX_SMCTP_VAR_TH2 << 8);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_CONF_CTIDX,
                          m_dbParam->ME_CONF_CTIDX_SML_TH1);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_CONF_MVEP_1,
                          m_dbParam->ME_CONF_MVEP_EN |
                              m_dbParam->ME_CONF_MVEP_CONF_OFST << 8 |
                              m_dbParam->ME_CONF_MVEP_VAR_WT_RS << 16);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_CONF_MVEP_VAR_1,
      m_dbParam->ME_CONF_MVEP_VAR_WT_X1 |
          m_dbParam->ME_CONF_MVEP_VAR_WT_X2 << 8 |
          m_dbParam->ME_CONF_MVEP_VAR_WT_Y1 << 16 |
          m_dbParam->ME_CONF_MVEP_VAR_WT_Y2 << 24);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_CONF_MVEP_DC_1,
      m_dbParam->ME_CONF_MVEP_DC_WT_X1 | m_dbParam->ME_CONF_MVEP_DC_WT_X2 << 8 |
          m_dbParam->ME_CONF_MVEP_DC_WT_Y1 << 16 |
          m_dbParam->ME_CONF_MVEP_DC_WT_Y2 << 24);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_CONF_MVEP_LMC_1,
      m_dbParam->ME_CONF_MVEP_LMC_X1 | m_dbParam->ME_CONF_MVEP_LMC_X2 << 8 |
          m_dbParam->ME_CONF_MVEP_LMC_X3 << 16 |
          m_dbParam->ME_CONF_MVEP_LMC_Y1 << 24);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_CONF_MVEP_LMC_2,
      m_dbParam->ME_CONF_MVEP_LMC_Y2 | m_dbParam->ME_CONF_MVEP_LMC_Y3 << 8);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_SDGN_1,
                          m_dbParam->ME_SDGN_X1 | m_dbParam->ME_SDGN_X2 << 8 |
                              m_dbParam->ME_SDGN_X3 << 16 |
                              m_dbParam->ME_SDGN_X4 << 24);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_SDGN_2,
                          m_dbParam->ME_SDGN_Y1 | m_dbParam->ME_SDGN_Y2 << 8 |
                              m_dbParam->ME_SDGN_Y3 << 16 |
                              m_dbParam->ME_SDGN_Y4 << 24);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_SDGN_3,
      m_dbParam->ME_SDGN_EN_A | m_dbParam->ME_SDGN_EN_B << 1 |
          m_dbParam->ME_SDGN_EN_C << 2 | m_dbParam->ME_SDGN_EN_D << 3);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_LCL_DECONF_1,
      m_dbParam->ME_LCL_DECONF_EN | m_dbParam->ME_LCL_DECONF_DLTVAR_EN << 1);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_LCL_DECONF_2,
                          m_dbParam->ME_LCL_DECONF_BG_BSS_RATIO |
                              m_dbParam->ME_LCL_DECONF_FD_BSS_RATIO << 16);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_LARGE_MV_1,
      m_dbParam->ME_LARGE_MV_TXTR_EN | m_dbParam->ME_LARGE_MV_THD << 16);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_LARGE_MV_2,
      m_dbParam->ME_LARGE_MV_SAD_THD | m_dbParam->ME_LARGE_MV_RATIO << 16);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_LARGE_MV_3,
      m_dbParam->ME_LARGE_MV_TXTR_WEI | m_dbParam->ME_LARGE_MV_TXTR_THD << 16);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MPME_HG,
                          m_dbParam->ME_MPME_HG_M1_CONF_TH << 16 |
                              m_dbParam->ME_MPME_HG_M2_CONF_TH << 24);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MPME_TXTLVL,
                          m_dbParam->ME_MPME_TXTLVL_NOISE_TH_H |
                              m_dbParam->ME_MPME_TXTLVL_NOISE_TH_V << 8);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MPME_GMV_PNLTY_1,
      m_dbParam->ME_MPME_TOTAL_PNLTY_GAIN |
          m_dbParam->ME_MPME_NEW_GMV_PNLTY_MODE << 8 |
          m_dbParam->ME_MPME_GMV_PNLTY_GAIN_M1_A << 16 |
          m_dbParam->ME_MPME_GMV_PNLTY_CLIP_M1_A << 24);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MPME_GMV_PNLTY_2,
      m_dbParam->ME_MPME_GMV_PNLTY_MVDF_TH_M1_B |
          m_dbParam->ME_MPME_GMV_PNLTY_GAIN_M1_B << 8 |
          m_dbParam->ME_MPME_GMV_PNLTY_CLIP_M1_B << 16 |
          m_dbParam->ME_MPME_GMV_PNLTY_MVDF_TH_C1_B << 24);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MPME_GMV_PNLTY_3,
      m_dbParam->ME_MPME_GMV_PNLTY_GAIN_C1_B |
          m_dbParam->ME_MPME_GMV_PNLTY_CLIP_C1_B << 8 |
          m_dbParam->ME_MPME_GMV_PNLTY_MVDF_TH_M2_B << 16 |
          m_dbParam->ME_MPME_GMV_PNLTY_GAIN_M2_B << 24);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MPME_GMV_PNLTY_4,
      m_dbParam->ME_MPME_GMV_PNLTY_CLIP_M2_B |
          m_dbParam->ME_MPME_GMV_PNLTY_MVDF_TH_C2_B << 8 |
          m_dbParam->ME_MPME_GMV_PNLTY_GAIN_C2_B << 16 |
          m_dbParam->ME_MPME_GMV_PNLTY_CLIP_C2_B << 24);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MPME_SMTH_PNLTY_1,
      m_dbParam->ME_MPME_NEW_SMTH_PNLTY_MODE |
          m_dbParam->ME_MPME_SMTH_PNLTY_TXTLVL_TH0 << 8 |
          m_dbParam->ME_MPME_SMTH_PNLTY_TXTLVL_TH1 << 16);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MPME_SMTH_PNLTY_2,
      m_dbParam->ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_RAND |
          m_dbParam->ME_MPME_SMTH_PNLTY_MVGAIN_LOW_RAND << 8 |
          m_dbParam->ME_MPME_SMTH_PNLTY_CLIP_RAND << 16 |
          m_dbParam->ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_TEMP << 24);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MPME_SMTH_PNLTY_3,
      m_dbParam->ME_MPME_SMTH_PNLTY_MVGAIN_LOW_TEMP |
          m_dbParam->ME_MPME_SMTH_PNLTY_CLIP_TEMP << 8 |
          m_dbParam->ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_GMV_M1 << 16 |
          m_dbParam->ME_MPME_SMTH_PNLTY_MVGAIN_LOW_GMV_M1 << 24);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MPME_SMTH_PNLTY_4,
      m_dbParam->ME_MPME_SMTH_PNLTY_CLIP_GMV_M1 |
          m_dbParam->ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_GMV_C1 << 8 |
          m_dbParam->ME_MPME_SMTH_PNLTY_MVGAIN_LOW_GMV_C1 << 16 |
          m_dbParam->ME_MPME_SMTH_PNLTY_CLIP_GMV_C1 << 24);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MPME_SMTH_PNLTY_5,
      m_dbParam->ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_GMV_M2 |
          m_dbParam->ME_MPME_SMTH_PNLTY_MVGAIN_LOW_GMV_M2 << 8 |
          m_dbParam->ME_MPME_SMTH_PNLTY_CLIP_GMV_M2 << 16 |
          m_dbParam->ME_MPME_SMTH_PNLTY_MVGAIN_HIGH_GMV_C2 << 24);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MPME_SMTH_PNLTY_6,
      m_dbParam->ME_MPME_SMTH_PNLTY_MVGAIN_LOW_GMV_C2 |
          m_dbParam->ME_MPME_SMTH_PNLTY_CLIP_GMV_C2 << 8);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MPME_GMV_CLST_1,
      m_dbParam->ME_MPME_GMV_CLST_MODE |
          m_dbParam->ME_MPME_GMV_CLST_TXTLVL_TH << 8 |
          m_dbParam->ME_MPME_GMV_CLST_MVDF_TH << 16);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_MPME_GMV_CLST_2,
      m_dbParam->ME_MPME_GMV_CLST_B_RTO_TH |
          m_dbParam->ME_MPME_GMV_CLST_B_CNT_TH << 8 |
          m_dbParam->ME_MPME_GMV_CLST_F_RTO_TH << 16 |
          m_dbParam->ME_MPME_GMV_CLST_F_CNT_TH << 24);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_RSV_0,
                          m_dbParam->ME_RSV_0_0 | m_dbParam->ME_RSV_0_1 << 16);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_RSV_1,
                          m_dbParam->ME_RSV_1_0 | m_dbParam->ME_RSV_1_1 << 16);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_RSV_2,
                          m_dbParam->ME_RSV_2_0 | m_dbParam->ME_RSV_2_1 << 16);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_RSV_3,
                          m_dbParam->ME_RSV_3_0 | m_dbParam->ME_RSV_3_1 << 16);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_RSV_4,
                          m_dbParam->ME_RSV_4_0 | m_dbParam->ME_RSV_4_1 << 16);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_RSV_5,
                          m_dbParam->ME_RSV_5_0 | m_dbParam->ME_RSV_5_1 << 16);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_RSV_6,
                          m_dbParam->ME_RSV_6_0 | m_dbParam->ME_RSV_6_1 << 16);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_RSV_7,
                          m_dbParam->ME_RSV_7_0 | m_dbParam->ME_RSV_7_1 << 16);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_RSV_8,
                          m_dbParam->ME_RSV_8_0 | m_dbParam->ME_RSV_8_1 << 16);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_RSV_9,
                          m_dbParam->ME_RSV_9_0 | m_dbParam->ME_RSV_9_1 << 16);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_RSV_10,
      m_dbParam->ME_RSV_10_0 | m_dbParam->ME_RSV_10_1 << 16);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_RSV_11,
      m_dbParam->ME_RSV_11_0 | m_dbParam->ME_RSV_11_1 << 16);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_RSV_12,
      m_dbParam->ME_RSV_12_0 | m_dbParam->ME_RSV_12_1 << 16);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_RSV_13,
      m_dbParam->ME_RSV_13_0 | m_dbParam->ME_RSV_13_1 << 16);
  m_pCore->updateExifInfo(
      (unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_RSV_14,
      m_dbParam->ME_RSV_14_0 | m_dbParam->ME_RSV_14_1 << 16);
  m_pCore->updateExifInfo((unsigned int)DEBUG_MF_TAG_T::MF_TAG_ME_VERSION,
                          m_dbParam->ME_VERSION);
}

}  // namespace mfll
