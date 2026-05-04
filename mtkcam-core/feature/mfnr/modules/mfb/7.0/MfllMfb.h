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
#ifndef FEATURE_MFNR_MODULES_MFB_7_0_MFLLMFB_H_
#define FEATURE_MFNR_MODULES_MFB_7_0_MFLLMFB_H_

#include <mtkcam-core/feature/mfnr/IMfllMfb.h>

#define LOG_TAG "MfllCore/Mfb"
#include <mtkcam-core/feature/mfnr/MfllLog.h>

// MTKCAM
#include <mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include <tuning_mapping/cam_idx_struct_ext.h>

// CUSTOM (platform)
#include <isp_tuning/isp_tuning.h>

// STL
#include <chrono>
#include <condition_variable>
#include <cstdint>     // intptr_t
#include <deque>       // std::deque
#include <functional>  // std::function
#include <memory>      // std::unique_ptr
#include <mutex>
#include <unordered_map>  // std::unordered_map
#include <vector>

#include "mtkcam-interfaces/utils/odt/IOnDeviceTuning.h"
#include "MfllIspProfiles.h"
#include "mtkcam-core/hw/imgstream/IImgStream.h"
#include "mtkcam-interfaces/isphal/IHalISPAdapter.h"
#include "mtkcam-interfaces/isphal/IspTuningMeta.h"

// using NS3Av3::IHalISP;
// using NS3Av3::MetaSet_T;
// using NS3Av3::TuningParam;
using mcam::IImageBuffer;
using mtk::ispcf::IHalISPAdapter;
using NSCam::IMetadata;
using NSCam::MPoint;
using NSCam::MRect;
using NSCam::MSize;
using NSCam::NSImgStream::FrameParams;
using NSCam::NSImgStream::IImgStream;
using NSCam::NSImgStream::ImgExtraParam;
using NSCam::NSImgStream::ImgParams;
using NSCam::NSImgStream::PortInfo;

using NSCam::TuningUtils::DUMP_FEATURE_CAPTURE;
using NSCam::TuningUtils::DUMP_FEATURE_OFF;
using NSCam::TuningUtils::eModule;
using NSCam::TuningUtils::IOdtUtils;

// using NSCam::NSIoPipe::NSPostProc::INormalStream;
// using namespace NSCam::TuningUtils;

// /* MFB new APIs */
// using NSCam::NSIoPipe::NSEgn::EGNParams;
// using NSCam::NSIoPipe::NSEgn::IEgnStream;
// using NSCam::NSIoPipe::NSMFB20::MSFConfig;
// using NSCam::NSIoPipe::NSMFB20::MSSConfig;

namespace mfll {

/* P2 callback Cookie typedef */
namespace MfllMfb_Imp {
#define CHECKSUM_BUFSIZE 4

constexpr const uint32_t COOKIE_CHECKSUM1 = 0xC00C1E01;
constexpr const uint32_t COOKIE_CHECKSUM2 = 0xC00C1E02;
constexpr const uint32_t COOKIE_CHECKSUM3 = 0xC00C1E03;
constexpr const uint32_t COOKIE_CHECKSUM4 = 0xC00C1E04;

struct P2Cookie {
  // we do not use atomic or volatile to sepcify checksum because we want to
  // check visible side-effect problem too.
  uint32_t __checkBuffer1[CHECKSUM_BUFSIZE][4];
  uint32_t __checksum1;
  std::mutex __mtx;
  uint32_t __checksum2;
  std::condition_variable __cv;
  uint32_t __checksum3;
  std::atomic<int> __signaled;
  uint32_t __checksum4;
  uint32_t __checkBuffer2[CHECKSUM_BUFSIZE][4];
  //
  P2Cookie() : __checkBuffer1{}, __checkBuffer2{} {
    __checksum1 = COOKIE_CHECKSUM1;
    __checksum2 = COOKIE_CHECKSUM2;
    __checksum3 = COOKIE_CHECKSUM3;
    __checksum4 = COOKIE_CHECKSUM4;
    __signaled.store(0, std::memory_order_seq_cst);
  };
};

inline void checkSumDump(const P2Cookie& c) {
  for (int i = 0; i < CHECKSUM_BUFSIZE; i++)
    mfllLogI("%s: __checkBuffer1[%d]  %#x  %#x  %#x  %#x", __FUNCTION__, i,
             c.__checkBuffer1[i][0], c.__checkBuffer1[i][1],
             c.__checkBuffer1[i][2], c.__checkBuffer1[i][3]);
  //
  mfllLogI(
      "%s: __checksum1=%#x, __checksum2=%#x, __checksum3=%#x, __checksum4=%#x",
      __FUNCTION__, c.__checksum1, c.__checksum2, c.__checksum3, c.__checksum4);
  //
  for (int i = 0; i < CHECKSUM_BUFSIZE; i++)
    mfllLogI("%s: __checkBuffer2[%d]  %#x  %#x  %#x  %#x", __FUNCTION__, i,
             c.__checkBuffer2[i][0], c.__checkBuffer2[i][1],
             c.__checkBuffer2[i][2], c.__checkBuffer2[i][3]);
}

inline bool isValidCookie(const P2Cookie& c) {
  if (__builtin_expect(c.__checksum1 != COOKIE_CHECKSUM1, false)) {
    mfllLogE("checksum doesn't match, expected,real=%#x, %#x", COOKIE_CHECKSUM1,
             c.__checksum1);
    return false;
  }
  if (__builtin_expect(c.__checksum2 != COOKIE_CHECKSUM2, false)) {
    mfllLogE("checksum doesn't match, expected,real=%#x, %#x", COOKIE_CHECKSUM2,
             c.__checksum2);
    return false;
  }
  if (__builtin_expect(c.__checksum3 != COOKIE_CHECKSUM3, false)) {
    mfllLogE("checksum doesn't match, expected,real=%#x, %#x", COOKIE_CHECKSUM3,
             c.__checksum3);
    return false;
  }
  if (__builtin_expect(c.__checksum4 != COOKIE_CHECKSUM4, false)) {
    mfllLogE("checksum doesn't match, expected,real=%#x, %#x", COOKIE_CHECKSUM4,
             c.__checksum4);
    return false;
  }
  return true;
}
#undef CHECKSUM_BUFSIZE

enum PQSerialID { WDMAO_SID = 0x01, WROTO_SID = 0x02 };
};  // namespace MfllMfb_Imp

class MfllMfb : public IMfllMfb {
 public:
  MfllMfb(void);
  virtual ~MfllMfb(void);

  /* implementations of IMfllMfb */
 public:
  enum MfllErr init(int sensorId) override;

  void setMfllCore(IMfllCore* c) override;

  void setShotMode(const enum MfllMode& mode) override;

  enum MfllErr encodeMe(unsigned int index,
                        IMfllImageBuffer* input,
                        IMfllImageBuffer* output,
                        IMfllImageBuffer* tncso) override;

  enum MfllErr encodeDownScaling(unsigned int index,
                                 vector<IMfllImageBuffer*>& pyramid,
                                 IMfllImageBuffer* mc,
                                 IMfllImageBuffer* warping = nullptr,
                                 IMfllImageBuffer* vb1 = nullptr) override;

  enum MfllErr encodeDownScalingValidBit(
      unsigned int index,
      vector<IMfllImageBuffer*>& vb) override;

  enum MfllErr encodeMultiScaleBlend(
      unsigned int index,
      vector<IMfllImageBuffer*>& base,
      vector<IMfllImageBuffer*>& ref,
      vector<IMfllImageBuffer*>& out,
      vector<IMfllImageBuffer*>& wt_in,
      vector<IMfllImageBuffer*>& wt_out,
      vector<IMfllImageBuffer*>& vb,
      vector<IMfllImageBuffer*>& tnr_in,
      vector<IMfllImageBuffer*>& tnr_out,
      vector<IMfllImageBuffer*>& motion,
      IMfllImageBuffer* difference,
      IMfllImageBuffer* conf,
      IMfllImageBuffer* tncso = nullptr,
      IMfllImageBuffer* thumbnail = nullptr,
      const MRect& output_crop = MRect(),
      const uint32_t output_transform = 0,
      const MRect& thumbnail_crop = MRect(),
      const uint32_t thumbnail_transform = 0,
      IMfllImageBuffer* output2 = nullptr,
      const MRect& output2_crop = MRect(),
      const uint32_t output2_transform = 0) override;

  enum MfllErr encodeMultiScaleBlend_AIColor(
      unsigned int index,
      vector<IMfllImageBuffer*>& base,
      vector<IMfllImageBuffer*>& ref,
      vector<IMfllImageBuffer*>& out,
      vector<IMfllImageBuffer*>& wt_in,
      vector<IMfllImageBuffer*>& wt_out,
      vector<IMfllImageBuffer*>& vb,
      vector<IMfllImageBuffer*>& tnr_in,
      vector<IMfllImageBuffer*>& tnr_out,
      vector<IMfllImageBuffer*>& motion,
      IMfllImageBuffer* difference,
      IMfllImageBuffer* conf,
      IMfllImageBuffer* tncso = nullptr,
      IMfllImageBuffer* thumbnail = nullptr,
      const MRect& output_crop = MRect(),
      const uint32_t output_transform = 0,
      const MRect& thumbnail_crop = MRect(),
      const uint32_t thumbnail_transform = 0,
      IMfllImageBuffer* output2 = nullptr,
      const MRect& output2_crop = MRect(),
      const uint32_t output2_transform = 0) override;

  enum MfllErr encodeCSCconvertBits(unsigned int index,
                                    IMfllImageBuffer* input,
                                    IMfllImageBuffer* input2,
                                    IMfllImageBuffer* output,
                                    IMfllImageBuffer* output2) override;

  enum MfllErr setSyncPrivateData(const std::deque<void*>& dataset) override;

  enum MfllErr setHalMetaOutput(void* pMeta) override;

  enum MfllErr setAppMetaOutput(void* pMeta) override;

  enum MfllErr setMixDebug(std::shared_ptr<IMfllImageBuffer> buffer) override;

  size_t getAIcolorStatSize() { return m_imgsysAIcolorStatSize; }

  enum MfllErr getAIcolorSemanticMap(std::shared_ptr<IMfllImageBuffer> buffer);

  /* private interface */
 protected:
  enum MfllErr bfme(int index,
                    mcam::IImageBuffer* input,
                    mcam::IImageBuffer* output,
                    mcam::IImageBuffer* tncso);

  enum MfllErr ds_first(int index, vector<mcam::IImageBuffer*>& pyramid);

  enum MfllErr ds_second(int index, vector<mcam::IImageBuffer*>& pyramid);

  enum MfllErr mcds_first(int index,
                          vector<mcam::IImageBuffer*>& pyramid,
                          mcam::IImageBuffer* mc,
                          mcam::IImageBuffer* warping,
                          mcam::IImageBuffer* vb1);

  enum MfllErr mcds_second(int index,
                           vector<mcam::IImageBuffer*>& pyramid,
                           mcam::IImageBuffer* mc,
                           mcam::IImageBuffer* warping,
                           mcam::IImageBuffer* vb1);

  enum MfllErr mcds_vb_first(int index, vector<mcam::IImageBuffer*>& vb);

  enum MfllErr mcds_vb_second(int index, vector<mcam::IImageBuffer*>& vb);

  enum MfllErr msbld(int index,
                     vector<mcam::IImageBuffer*>& base,
                     vector<mcam::IImageBuffer*>& ref,
                     vector<mcam::IImageBuffer*>& out,
                     vector<mcam::IImageBuffer*>& wt_in,
                     vector<mcam::IImageBuffer*>& wt_out,
                     vector<mcam::IImageBuffer*>& vb,
                     vector<mcam::IImageBuffer*>& tnr_in,
                     vector<mcam::IImageBuffer*>& tnr_out,
                     vector<mcam::IImageBuffer*>& motion,
                     mcam::IImageBuffer* difference,
                     mcam::IImageBuffer* conf);

  enum MfllErr after(int index,
                     vector<mcam::IImageBuffer*>& base,
                     vector<mcam::IImageBuffer*>& ref,
                     vector<mcam::IImageBuffer*>& out,
                     vector<mcam::IImageBuffer*>& wt_in,
                     vector<mcam::IImageBuffer*>& wt_out,
                     vector<mcam::IImageBuffer*>& vb,
                     vector<mcam::IImageBuffer*>& tnr_in,
                     vector<mcam::IImageBuffer*>& tnr_out,
                     vector<mcam::IImageBuffer*>& motion,
                     mcam::IImageBuffer* difference,
                     mcam::IImageBuffer* conf,
                     mcam::IImageBuffer* tncso,
                     mcam::IImageBuffer* thumbnail,
                     mcam::IImageBuffer* output2,
                     const MRect& output_crop,
                     const uint32_t output_transform,
                     const MRect& thumbnail_crop,
                     const uint32_t thumbnail_transform,
                     const MRect& output2_crop,
                     const uint32_t output2_transform);

  enum MfllErr after_AIcolor1(int index,
                     vector<mcam::IImageBuffer*>& base,
                     vector<mcam::IImageBuffer*>& ref,
                     vector<mcam::IImageBuffer*>& out,
                     vector<mcam::IImageBuffer*>& wt_in,
                     vector<mcam::IImageBuffer*>& wt_out,
                     vector<mcam::IImageBuffer*>& vb,
                     vector<mcam::IImageBuffer*>& tnr_in,
                     vector<mcam::IImageBuffer*>& tnr_out,
                     vector<mcam::IImageBuffer*>& motion,
                     mcam::IImageBuffer* difference,
                     mcam::IImageBuffer* conf,
                     mcam::IImageBuffer* tncso,
                     mcam::IImageBuffer* thumbnail,
                     mcam::IImageBuffer* output2,
                     const MRect& output_crop,
                     const uint32_t output_transform,
                     const MRect& thumbnail_crop,
                     const uint32_t thumbnail_transform,
                     const MRect& output2_crop,
                     const uint32_t output2_transform);

  enum MfllErr after_AIcolor2(int index,
                     vector<mcam::IImageBuffer*>& base,
                     vector<mcam::IImageBuffer*>& ref,
                     vector<mcam::IImageBuffer*>& out,
                     vector<mcam::IImageBuffer*>& wt_in,
                     vector<mcam::IImageBuffer*>& wt_out,
                     vector<mcam::IImageBuffer*>& vb,
                     vector<mcam::IImageBuffer*>& tnr_in,
                     vector<mcam::IImageBuffer*>& tnr_out,
                     vector<mcam::IImageBuffer*>& motion,
                     mcam::IImageBuffer* difference,
                     mcam::IImageBuffer* conf,
                     mcam::IImageBuffer* tncso,
                     mcam::IImageBuffer* thumbnail,
                     mcam::IImageBuffer* output2,
                     const MRect& output_crop,
                     const uint32_t output_transform,
                     const MRect& thumbnail_crop,
                     const uint32_t thumbnail_transform,
                     const MRect& output2_crop,
                     const uint32_t output2_transform);

  enum MfllErr csc_convertion(unsigned int index,
                              vector<mcam::IImageBuffer*> input,
                              vector<mcam::IImageBuffer*> output);

  enum MfllErr initMfbTuningBuf(const vector<mcam::IImageBuffer*>& pyramid,
                                mcam::IImageBuffer* dceso,
                                MINT32 frameIndex);

  IMetadata* getMainAppMetaLocked() const;
  IMetadata* getMainHalMetaLocked() const;

  IMetadata* getAppMetaLocked(int index) const;
  IMetadata* getHalMetaLocked(int index) const;

  enum MfllErr checkInit();

  size_t getBitDepth(NSCam::EImageFormat fmt);

  void getRequestInfo(MINT32& requestNo,
                      MINT32& frameNum,
                      MINT32& uniqueKey,
                      int index);

  void fillNDDInfo(FrameParams& fparam, int index, int scale);

  bool loadOdtImage(mcam::IImageBuffer* pOdtBuf,
                    eModule port,
                    NSIspTuning::EStage_T stage,
                    unsigned int index,
                    int layer = -1);

  void loadBlendImage(vector<mcam::IImageBuffer*>& base,
                      vector<mcam::IImageBuffer*>& ref,
                      vector<mcam::IImageBuffer*>& out,
                      vector<mcam::IImageBuffer*>& wt_in,
                      vector<mcam::IImageBuffer*>& vb,
                      vector<mcam::IImageBuffer*>& tnr_in,
                      vector<mcam::IImageBuffer*>& motion,
                      mcam::IImageBuffer* difference,
                      mcam::IImageBuffer* conf);

  void waitDeque(MfllMfb_Imp::P2Cookie& cookie,
                 const char* name);
  void getAISegResult();

  void setCropInfo(PortInfo& info, const MRect& crop);

  mtk::isphal::Buffer ToIspHalBuffer(const mcam::IImageBuffer* pImgBuf);
  mtk::isphal::ImageBuffer ToIspHalImageBuffer(
      const mcam::IImageBuffer* pImgBuf);

  /* attributes */
 private:
  /* thread-safe protector */
  mutable std::mutex m_mutex;

 private:
  int m_sensorId;
  enum MfllMode m_shotMode;
  void* m_syncPrivateData;
  size_t m_syncPrivateDataSize;

  IMfllCore* m_pCore;

  volatile int m_encodeYuvCount;
  volatile int m_blendCount;
  volatile bool m_bIsInited;

  bool m_bExifDumpped[STAGE_SIZE];

  IMetadata* m_pMainMetaApp;
  IMetadata* m_pMainMetaHal;
  IMetadata* m_pOutMetaApp;
  IMetadata* m_pOutMetaHal;

  std::shared_ptr<IMfllImageBuffer> m_pMixDebugBuffer;

  std::shared_ptr<IImgStream> m_pImgStream;
  std::shared_ptr<IHalISPAdapter> m_pIspHal;
  size_t m_imgsysMetaSize;
  size_t m_imgsysAIcolorStatSize;

  std::shared_ptr<IOdtUtils> m_pOdtUtils;
  MINT32 m_perstage_odt;

  std::deque<IMetadata*> m_vMetaApp;
  std::deque<IMetadata*> m_vMetaHal;

  mtk::isphal::AiCaptureInfo m_aiColorInfo;
  mtk::isphal::AiCaptureInfo m_contentSmartInfo;
  mtk::isphal::AiStrengthMapInfo m_nrStrengthMapInfo;
  mtk::isphal::AiStrengthMapInfo m_eeStrengthMapInfo;

  /* tuning buffers (ISP) */
 private:
  struct MyTuningBuf {
    std::unique_ptr<char[]> data;
    size_t size;
    volatile bool isInited;
    //
    MyTuningBuf() : size(0), isInited(false) {}
    ~MyTuningBuf() = default;
  };

  /* tuning buffers */
  MyTuningBuf m_tuningBuf;
  MyTuningBuf m_tuningBufMsf[MFLL_MAX_FRAMES][MFLL_MAX_PYRAMID_SIZE];
  MyTuningBuf m_tuningBufMsfTbl[MFLL_MAX_FRAMES][MFLL_MAX_PYRAMID_SIZE];
  MyTuningBuf m_tuningBufMsfP2[MFLL_MAX_PYRAMID_SIZE];
  MyTuningBuf m_tuningBufMss[MFLL_MAX_FRAMES];
  //   FILE_DUMP_NAMING_HINT m_nddHintMss;
  //   FILE_DUMP_NAMING_HINT m_nddHintMsf;

  MfllMfb_Imp::P2Cookie m_bfmeCookie[MFLL_MAX_FRAMES];
  MfllMfb_Imp::P2Cookie m_dsCookie[MFLL_MAX_FRAMES * 2];
  MfllMfb_Imp::P2Cookie m_vbCookie[MFLL_MAX_FRAMES * 2];
  MfllMfb_Imp::P2Cookie m_msbldCookie[MFLL_MAX_FRAMES];
  MfllMfb_Imp::P2Cookie m_cscCookie;

  /* tuning image buffers, for lock BFBLD usage */
  void* m_pBPCI;
};
};      /* namespace mfll */
#endif  // FEATURE_MFNR_MODULES_MFB_7_0_MFLLMFB_H_
