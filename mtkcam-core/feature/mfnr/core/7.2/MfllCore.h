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
#ifndef FEATURE_MFNR_CORE_7_2_MFLLCORE_H_
#define FEATURE_MFNR_CORE_7_2_MFLLCORE_H_

#include <mtkcam-core/feature/mfnr/MfllDefs.h>
#include <mtkcam-core/feature/mfnr/MfllTypes.h>

/* interfaces */
#include <mtkcam-core/feature/mfnr/IMfllBss.h>
#include <mtkcam-core/feature/mfnr/IMfllCapturer.h>
#include <mtkcam-core/feature/mfnr/IMfllCore.h>
#include <mtkcam-core/feature/mfnr/IMfllEventListener.h>
#include <mtkcam-core/feature/mfnr/IMfllEvents.h>
#include <mtkcam-core/feature/mfnr/IMfllImageBuffer.h>
#include <mtkcam-core/feature/mfnr/IMfllMemc.h>
#include <mtkcam-core/feature/mfnr/IMfllMfb.h>
#include <mtkcam-core/feature/mfnr/IMfllNvram.h>
#include <mtkcam-core/feature/AIColor/ICaptureAIColor.h>
#include <mtkcam-core/feature/featurePipe/CaptureTuningProvider.h>
#include <tuning_mapping/cam_idx_struct_sw_top_ctrl.h>
#include <mtkcam-interfaces/utils/ScenarioRecorder/IScenarioRecorder.h>
#include <mtkcam-interfaces/utils/ScenarioRecorder/ScenarioRecorderDef.h>

/* plug-in */
#include <mtkcam-core/feature/mfnr/MfllProperty.h>
#include "MfllFeatureDump.h"
#include "MfllFeatureFeed.h"
#include "MfllFeatureMrp.h"
#include "MfllFeaturePerf.h"

/* thread-safe access ImageBufferPack */
#include "ImageBufferPack.h"

/* standard libs */
#include <pthread.h>  // pthread_t, pthread_mutex_t
#include <semaphore.h>
#include <atomic>
#include <cstdint>
#include <deque>
#include <future>
#include <memory>
#include <string>
#include <vector>

using std::vector;  // use std::vector as vector
using NSCam::plugin::IMFNRBufferManager;

/* Image format definition */
#define MFLL_IMAGE_FORMAT_RAW ImageFormat_Raw10
// due to imgo not support ImageFormat Y8/NV12/NV21,
// use the Nv16(2 planes) to tranform 2 palnes YUV422,
// and query the first palne Y for Memc algo.
#define MFLL_IMAGE_FORMAT_DS getInputYuvFmtDs()
#define MFLL_IMAGE_FORMAT_AFBLD getInputYuvFmtAfbld()
#define MFLL_IMAGE_FORMAT_YUV_Q getInputYuvFmtYuvQ()
#define MFLL_IMAGE_FORMAT_YUV_FULL getInputYuvFmtYuvFull()
#define MFLL_IMAGE_FORMAT_YUV_BASE getInputYuvFmtYuvBase()
#define MFLL_IMAGE_FORMAT_YUV_GOLDEN getInputYuvFmtYuvGolden()
#define MFLL_IMAGE_FORMAT_YUV_MC_WORKING getInputYuvFmtYuvMcWorking()
#define MFLL_IMAGE_FORMAT_YUV_WORKING getInputYuvFmtYuvWorking()
#define MFLL_IMAGE_FORMAT_YUV_BFME getInputYuvFmtYuvBFME()
#define MFLL_IMAGE_FORMAT_WEIGHTING getInputYuvFmtWeightingTable()
#define MFLL_IMAGE_FORMAT_MEMC_WORKING getInputYuvFmtMemcWorking()

/* number of DS buffer pyramid for memory-reduce */
#define MFLL_MAX_DS_NUMBER 3

namespace mfll {

/* TO-DO: move to pyramidimages' header file*/

class PyramidImages {
 public:
  PyramidImages(void) { m_Size = 0; }
  ~PyramidImages(void) {}

  void setSize(size_t t) { m_Size = t; }
  size_t getSize(void) { return m_Size; }

  vector<IMfllImageBuffer*> getBuffers() {
    std::lock_guard<std::mutex> __l(this->locker);

    vector<IMfllImageBuffer*> ret;

    if (m_Size > MFLL_MAX_PYRAMID_SIZE)
      return ret;

    ret.resize(m_Size);
    for (size_t i = 0; i < ret.size(); i++)
      ret[i] = images[i].getImgBufLocked().get();

    return ret;
  }

 public:
  void releaseBufLocked() noexcept {
    std::lock_guard<std::mutex> __l(this->locker);
    for (size_t i = 0; i < MFLL_MAX_PYRAMID_SIZE; i++)
      images[i].releaseBufLocked();
  }

  PyramidImages& operator=(PyramidImages* pBuffer) {
    for (size_t i = 0; i < MFLL_MAX_PYRAMID_SIZE; i++)
      this->images[i].imgbuf = (pBuffer) ? pBuffer->images[i].imgbuf : nullptr;

    return *this;
  }

 public:
  ImageBufferPack images[MFLL_MAX_PYRAMID_SIZE];

 private:
  size_t m_Size;
  mutable std::mutex locker;
};

class MfllCore : public IMfllCore {
 public:
  MfllCore(void);
  virtual ~MfllCore(void);

  /* related modules */
 public:
  /* Event dispatcher */
  std::shared_ptr<IMfllEvents> m_event;

 public:
  /* module to provide captured frames */
  std::shared_ptr<IMfllCapturer> m_spCapturer;
  std::shared_ptr<IMfllMfb> m_spMfb;
  std::shared_ptr<IMfllMemc> m_spMemc[MFLL_MAX_FRAMES];
  std::shared_ptr<IMfllExifInfo> m_spExifInfo;
  std::shared_ptr<NSCam::CaptureAIColor::ICaptureAIColor> m_spAiColor;
  std::shared_ptr<IMFNRBufferManager> m_bufferManager;

  /* plug-in */
  std::shared_ptr<MfllProperty> m_spProperty;
  std::shared_ptr<MfllFeatureDump> m_spDump;
  std::shared_ptr<MfllFeatureFeed> m_spFeed;
  std::shared_ptr<MfllFeaturePerf> m_spPerfService;

  /* attributes */
 public:
  bool m_bShooted;
  pthread_mutex_t m_mutexShoot;  // protect shoot, makes MfllCore thread-safe
  MfllConfig_t m_cfg;
  int m_sensorId;                            // sensor Id
  unsigned int m_frameCapture;               // number of frame to capture
  unsigned int m_caputredCount;              // REAL captured frame number
  std::atomic<unsigned int> m_frameBlend;    // blending frame amount
  std::atomic<unsigned int> m_blendedCount;  // count frame blended in MFB stage
  std::atomic<unsigned int>
      m_bAsSingleFrame;  // represents capture as single frame
  int m_iso;
  int m_exposure;
  unsigned int m_memcInstanceNum;  // represents how many MfllMemc to be create
  enum MfllMode m_shotMode;        // shotMode
  enum MemcMode m_memcMode;
  enum RwbMode m_rwbMode;
  enum MrpMode m_mrpMode;
  unsigned int
      m_width;  // for mfll processed yuv size (all yuv buffer before mix-out)
  unsigned int
      m_height;  // for mfll processed yuv size (all yuv buffer before mix-out)
  unsigned int m_imgoWidth;   // for full raw size and full size
  unsigned int m_imgoHeight;  // for full raw size and full size
  unsigned int m_rrzoWidth;   // for rrzo size
  unsigned int m_rrzoHeight;  // for rrzo size
  unsigned int m_qwidth;      // for 1/4 size YUV
  unsigned int m_qheight;     // for 1//4 size YUV
  MSize m_pyramidSize[MFLL_MAX_PYRAMID_SIZE];
  int m_isFullSizeMc;         // represents is using full size MC
  bool m_byPassGmv;
  int m_uniqueKey;  // MTK_FEATURE_MULTIFRAME_UNIQUE_KEY of frame 0
  int m_ispTuningHint;
  int32_t m_colorSpace;
  NSCam::CaptureAIColor::ICaptureAIColor::ProposeOutParam m_enableAIcolor;

  /* Global motion vector retrieved by IMfllCapturer */
  unsigned int m_bssIndex[MFLL_MAX_FRAMES];
  vector<int64_t> m_timestampSync;  // for each setSyncPrivateData
  MfllMotionVector_t m_globalMv[MFLL_MAX_FRAMES];

  /* Debug information of MfllCore */
  MfllCoreDbgInfo_t m_dbgInfoCore;

  /* Middleware's frame information */
  std::atomic<MfllMiddlewareInfo_t> m_middlewareInfo;

  /* Mixing YUV frame buffer type */
  MixYuvBufferType m_mixYuvBufferType;
  mutable std::mutex m_mixYuvBufferTypeMx;
  std::condition_variable m_mixYuvBufferTypeCond;

  /* HAL Meta Output buffer */
  mutable std::mutex m_halMetaOutMx;
  /* APP Meta Output buffer */
  mutable std::mutex m_appMetaOutMx;

  std::atomic<bool> m_bThumbnailDone;

  std::atomic<bool>
      m_bDoDownscale;  // represents is using downscale denoise flow
  std::atomic<bool> m_bDoMemcDownScale;
  std::atomic<int> m_downscaleDividend;
  std::atomic<int> m_downscaleDivisor;

  std::deque<IMetadata*> m_vMetaApp;
  std::deque<IMetadata*> m_vMetaHal;
  /**
   *  Operation locks, these mthods may be invoked in different threads, we have
   * to make them thread-safe.
   */
 protected:
  std::mutex m_opLockDoAllocRawBuffer[MFLL_MAX_FRAMES];
  std::mutex m_opLockDoAllocRrzoBuffer[MFLL_MAX_FRAMES];
  std::mutex m_opLockDoAllocQYuvBuffer[MFLL_MAX_FRAMES];
  std::mutex m_opLockDoAllocBfmeBuffer[MFLL_MAX_FRAMES];
  std::mutex m_opLockDoAllocDsBuffer[MFLL_MAX_FRAMES];
  std::mutex m_opLockDoAllocMsbldBuffer[MFLL_MAX_FRAMES];
  std::mutex m_opLockDoAllocYuvBase;
  std::mutex m_opLockDoAllocYuvGolden;
  std::mutex m_opLockDoAllocYuvWorking;
  std::mutex m_opLockDoAllocYuvMcWorking;
  std::mutex m_opLockDoAllocWeighting[2];
  std::mutex m_opLockDoAllocMemcWorking[MFLL_MAX_FRAMES];

  /* public attributes */
 public:
  /*  Bypass option can let you bypass any operation but conditions are still
   * necessary */
  MfllBypassOption_t m_bypass;  // MfllBypassOption_t

  /* used image buffers */
  /* phiscal buffer, costs memory */
  ImageBufferPack m_imgRaws[MFLL_MAX_FRAMES];
  ImageBufferPack m_imgRrzos[MFLL_MAX_FRAMES];
  ImageBufferPack
      m_imgYuvs[MFLL_MAX_FRAMES];  // may save full size or 1/4 size yuv buffers
  ImageBufferPack m_imgQYuvs[MFLL_MAX_FRAMES];  // saves 1/4 size yuv for ME if
                                                // using full size MC
  ImageBufferPack m_imgBfmeYuvs[MFLL_MAX_FRAMES];  // size is the same as Qyuv
  PyramidImages m_imgDsYuvs[MFLL_MAX_FRAMES];      // saves ds yuv buffers
  ImageBufferPack
      m_imgTncsoBuf[MFLL_MAX_FRAMES];  // saves TNCSO buffer from P2A
  ImageBufferPack m_imgYuvMcWorking;   // for Motion Compensation working
  ImageBufferPack m_imgYuvPostview;
  ImageBufferPack m_imgYuvThumbnail;
  ImageBufferPack m_imgYuvOutput2;
  ImageBufferPack m_imgSemantic;
  PyramidImages m_imgMsBlended[3];   // ping-pong buffers, takes [0], [1],
                                     // output takes [2]
  PyramidImages m_imgWeightings[2];  // ping-pong buffers takes [0], [1]
  PyramidImages m_imgReci;  // for per-stage ODT
  ImageBufferPack m_imgMemc[MFLL_MAX_FRAMES];  // working buffer for MEME
  ImageBufferPack m_imgYuvMixedWorking;  // for mixing stage by working buffer
  ImageBufferPack m_imgCSMCSI;  // for AI color F1 output CSMCSI
  ImageBufferPack m_imgCSMCSO;  // for AI color F1 output CSMCSO
  ImageBufferPack m_imgCSMCI;  // for AI color F0 input CSMCI
  ImageBufferPack m_imgSNRCSI;  // for content smart input SNRCSI
  ImageBufferPack m_imgEECSI;  // for content smart input EECSI

  MRect m_yuvOutputCropRgn;  // zoom crop region, if the size is 0, do not
                                  // apply crop
  MRect m_thumbnailCropRgn;  // zoom crop region, if the size is 0, do not
                                  // apply crop
  MRect m_yuvOutput2CropRgn;  // zoom crop region, if the size is 0, do not
                                  // apply crop
  MUINT32 m_yuvOutputTransform;
  MUINT32 m_thumbnailTransform;
  MUINT32 m_yuvOutput2Transform;

  /**
   *  During blending, MFLL will use two buffers as ping-pong buffers, e.g.:
   *  1st:    m_imgDsYuvs[0]    + m_imgDsYuvs[1] = m_imgMsBlended[0] (ping)
   *  2nd:    m_imgMsBlended[0] + m_imgDsYuvs[2] = m_imgMsBlended[1] (pong)
   *  3rd:    m_imgMsBlended[1] + m_imgDsYuvs[3] = m_imgMsBlended[0] (ping)
   *  ...
   *  last:   m_imgMsBlended[x] + m_imgDsYuvs[n] = m_imgMsBlended[2] (output)
   *
   *  Hence here we use these pointers to indicate the REAL meanful buffers.
   */
  PyramidImages* m_ptrImgYuvBase;  // indicates to full size base YUV
  PyramidImages* m_ptrImgYuvRef;   // indicates to any size reference YUV
  PyramidImages*
      m_ptrImgYuvBlended;  // indicates to blended YUV (same size with YUV base)
  ImageBufferPack* m_ptrImgYuvMixed;  // indicates to mixed YUV
  ImageBufferPack*
      m_ptrImgYuvMixedWorking;  // indicates to mixing YUV by working buffer
  ImageBufferPack* m_ptrImgYuvThumbnail;  // indicates to thumbnail YUV
  ImageBufferPack* m_ptrImgYuvOutput2;  // indicates to second out YUV
  ImageBufferPack* m_ptrImgSemantic;    // indicates to semantic map
  PyramidImages* m_ptrImgWeightingIn;   // indicates to input of weighting table
                                        // during blending
  PyramidImages* m_ptrImgWeightingOut;  // indicates to output of weighting
                                        // table during blending
  IMetadata* m_ptrHalMetaOut;           // HAL Meta Output buffer
  IMetadata* m_ptrAppMetaOut;           // APP Meta Output buffer

  /**
   *  Synchronization objects
   *
   *  We're using pthread_mutex_t for thread synchronization, here we defined
   *  that the default mutexes state to locked for these operations (blending,
   * mixing or ME/MC). All the operations have different condition which means
   *  to invoke an operaion, the operation will be executed after conditions
   * matched. For example: doEncodeYuvBase, which means to encode base RAW frame
   * to YUV frame. The conditions of this operation will be the base frame has
   * been decided.
   *
   *  So we will invoke just like:
   *
   *  // wait RAW buffers buffers are ready to use
   *  syncWaitDone(&m_syncBss);
   *
   *  to wait conditions matched.
   */
 public:
  /* operation sync objects */
  MfllSyncObj_t m_syncCapture;  // annonced done while capture is done
  MfllSyncObj_t
      m_syncAllocYuvQ[MFLL_MAX_FRAMES];  // annonced done while a single QYUV
                                         // buffer is allocated
  MfllSyncObj_t
      m_syncAllocBfme[MFLL_MAX_FRAMES];  // annonced done while a single BFME
                                         // buffer is allocated
  MfllSyncObj_t m_syncAllocDs[MFLL_MAX_FRAMES];     // annonced done while Ds
                                                    // buffers are allocated
  MfllSyncObj_t m_syncAllocMsbld[MFLL_MAX_FRAMES];  // annonced done while Msbld
                                                    // buffers are allocated

  MfllSyncObj_t m_syncCapturedRaw[MFLL_MAX_FRAMES];   // annonced done while a
                                                      // single RAW is captured
  MfllSyncObj_t m_syncCapturedYuvQ[MFLL_MAX_FRAMES];  // annonced done while a
                                                      // single QYUV is captured
  MfllSyncObj_t
      m_syncBfme[MFLL_MAX_FRAMES];  // annonced done while a BFME is done
  MfllSyncObj_t m_syncCapturedDs[MFLL_MAX_FRAMES];  // annonced done while a
                                                    // single Ds is captured
  MfllSyncObj_t m_syncCapturedVb[MFLL_MAX_FRAMES];  // annonced done while a
                                                    // single Vb is captured
  MfllSyncObj_t
      m_syncQueueYuvCapture[MFLL_MAX_FRAMES];  // annonced done while a new data
                                               // is inputed
  MfllSyncObj_t m_syncEncodeYuvBase;
  MfllSyncObj_t m_syncEncodeYuvGolden;
  MfllSyncObj_t m_syncBss;
  MfllSyncObj_t m_syncMotionEstimation[MFLL_MAX_FRAMES];
  MfllSyncObj_t m_syncMotionCompensation[MFLL_MAX_FRAMES];
  MfllSyncObj_t m_syncBlending[MFLL_MAX_FRAMES];
  MfllSyncObj_t m_syncMixing;

  /* implementations */
 public:
  virtual std::deque<IMetadata*> getMetaApp() { return m_vMetaApp; }
  virtual std::deque<IMetadata*> getMetaHal() { return m_vMetaHal; }
  virtual enum MfllErr init(const MfllConfig_t& cfg);
  virtual enum MfllErr doMfll();
  virtual enum MfllErr doCancel();
  virtual unsigned int getBlendFrameNum(void) { return m_frameBlend.load(); }
  virtual unsigned int getCaptureFrameNum(void) { return m_frameCapture; }
  virtual unsigned int getFrameBlendedNum(void) {
    return m_blendedCount.load();
  }
  virtual unsigned int getFrameCapturedNum(void) { return m_caputredCount; }
  virtual unsigned int getMemcInstanceNum(void) { return m_memcInstanceNum; }
  virtual unsigned int getIndexByNewIndex(const unsigned int& newIndex);
  virtual int getSensorId(void);
  virtual int getCurrentIso(void) const;
  virtual int getCurrentShutter(void) const;
  virtual unsigned int getVersion(void);
  virtual std::string getVersionString(void);
  virtual bool isShooted(void);
  virtual bool isThumbnailDone(void) { return m_bThumbnailDone.load(); }
  virtual bool isFullSizeMc(void);
  virtual enum MfllErr queueYuvCapture(
      int32_t requestNo,
      std::shared_ptr<IMfllImageBuffer>& sourceImg,
      std::shared_ptr<IMfllImageBuffer>& quarterImg,
      MfllMotionVector mv);
  virtual enum MfllErr queueYuvCapture(
      int32_t requestNo,
      std::shared_ptr<IMfllImageBuffer>& sourceImg,
      std::shared_ptr<IMfllImageBuffer>& quarterImg,
      std::shared_ptr<IMfllImageBuffer>& tncso,
      MfllMotionVector mv);
  virtual enum MfllErr setQueueYuvFramesCounts(uint32_t nums);
  virtual enum MfllErr registerEventListener(
      const std::shared_ptr<IMfllEventListener>& e);
  virtual enum MfllErr registerEventListenerNoLock(
      const std::shared_ptr<IMfllEventListener>& e,
      int useInsert = 0);
  virtual enum MfllErr removeEventListener(IMfllEventListener* e);
  virtual void onEvent(enum EventType t,
                       MfllEventStatus_t& status,
                       void* mfllCore,
                       void* param1 = NULL,
                       void* param2 = NULL);
  virtual void doneEvent(enum EventType t,
                         MfllEventStatus_t& status,
                         void* mfllCore,
                         void* param1 = NULL,
                         void* param2 = NULL);
  virtual enum MfllErr setBypassOption(const MfllBypassOption_t& b);
  virtual enum MfllErr setBypassOptionAsSingleFrame();
  virtual enum MfllErr setCaptureResolution(unsigned int width,
                                            unsigned int height);
  virtual enum MfllErr setRrzoResolution(unsigned int width,
                                         unsigned int height);
  virtual enum MfllErr setCapturer(
      const std::shared_ptr<IMfllCapturer>& capturer);
  virtual enum MfllErr setMfb(const std::shared_ptr<IMfllMfb>& mfb);
  virtual enum MfllErr setBufferManager(
      const std::shared_ptr<IMFNRBufferManager>& bm) {
    m_bufferManager = bm;
    return MfllErr_Ok;
  }
  virtual enum MfllErr setPostviewBuffer(
      const std::shared_ptr<IMfllImageBuffer>& buffer,
      const MfllRect_t& srcCropRgn);
  virtual enum MfllErr setThumbnailBuffer(
      const std::shared_ptr<IMfllImageBuffer>& buffer,
      const MUINT32& transform,
      const MRect& srcCropRgn);
  virtual enum MfllErr setMiddlewareInfo(const MfllMiddlewareInfo_t& info);
  virtual std::shared_ptr<IMfllMfb> getMfb(void);
  virtual std::shared_ptr<IMfllCapturer> getCapturer(void);
  virtual std::shared_ptr<IMfllImageBuffer> retrieveBuffer(
      const enum MfllBuffer& s,
      unsigned int index = 0);
  virtual std::shared_ptr<IMfllImageBuffer>
  retrievePyramidBuffer(const enum MfllBuffer& s,
                        unsigned int index = 0,
                        int stage = 0);
  virtual enum MfllErr releaseBuffer(const enum MfllBuffer& s,
                                     unsigned int index = 0);
  virtual enum MfllErr updateExifInfo(unsigned int key, uint32_t value);
  virtual const std::shared_ptr<IMfllExifInfo>& getExifContainer();
  virtual MfllMiddlewareInfo_t getMiddlewareInfo() const;

  virtual enum MfllErr setMixingBuffer(
      const MixYuvBufferType& type,
      const std::shared_ptr<IMfllImageBuffer>& buffer,
      const MUINT32& transform,
      const MRect& srcCropRgn);
  virtual enum MfllErr setMixingBuffer2(
      const std::shared_ptr<IMfllImageBuffer>& buffer,
      const MUINT32& transform,
      const MRect& srcCropRgn);
  virtual enum MfllErr setSemanticBuffer(
      const std::shared_ptr<IMfllImageBuffer>& buffer,
      const MUINT32& transform,
      const MRect& srcCropRgn);
  virtual MixYuvBufferType getMixingBufferType();
  virtual enum MfllErr setInputYuvFormat(const InputYuvFmt);
  virtual InputYuvFmt getInputYuvFormat() const;
  virtual enum MfllErr getBlendFrameSize(int& w, int& h);

  virtual enum MfllErr setSyncPrivateData(const std::deque<void*>& dataset);

  virtual enum MfllErr setHalMetaOutput(IMetadata* pMeta);

  virtual enum MfllErr setAppMetaOutput(IMetadata* pMeta);

  virtual void setDownscaleInfo(bool downscale_enabled,
                                int /*downscale_ratio*/,
                                int downscale_dividend = 0,
                                int downscale_divisor = 0) {
    m_bDoDownscale = (downscale_dividend != downscale_divisor);
    m_bDoMemcDownScale = downscale_enabled;
    m_downscaleDividend = downscale_dividend;
    m_downscaleDivisor = downscale_divisor;
    _updateSingeFrameBypassConfigLocked();
  }
  virtual bool isSingleFrame(void) { return m_bAsSingleFrame.load(); }
  virtual bool isDownscale(void) { return m_bDoDownscale.load(); }
  virtual bool isMemcDownscale(void) { return m_bDoMemcDownScale.load(); }
  virtual int getDownscaleDividend(void) { return m_downscaleDividend.load(); }
  virtual int getDownscaleDivisor(void) { return m_downscaleDivisor.load(); }
  virtual enum MfllErr setIspTuningHint(const int ISP_TuningHint);
  virtual int getIspTuningHint(void) { return m_ispTuningHint; }
  virtual void* getCaptureAIColor() {
      return reinterpret_cast<void*>(m_spAiColor.get()); }

  /* helper function */
 public:
  /* Check the current condition, if we need resized Y8 buffers */
  virtual bool _isNeedResizedYBuffer(void);
  /* helper function to update bypass configuration */
  virtual void _updateSingeFrameBypassConfigLocked(void);

  /* threads, we use std::async to begin threads */
 public:
  struct FuturePack {
    std::future<void> fu;
    std::mutex mx;
    inline void wait() {
      if (fu.valid())
        fu.wait();
    }
  };

 public:
  virtual void tellsFutureAllocateMemory();
  virtual void tellsFutureAllocateMemoryLite();
  virtual void tellsFuturePhase1();
  virtual void tellsFuturePhase2();
  virtual void tellsFuturePhase2_Ds();
  virtual void tellsFutureMemc();
  virtual void tellsFutureDs();
  virtual void tellsFutureVb();
  virtual void tellsFutureDsVb();

 protected:
  FuturePack m_futureMemory;
  FuturePack m_futurePhase1;
  FuturePack m_futurePhase2;
  FuturePack m_futurePhase2_Ds;
  FuturePack m_futureMemc;
  FuturePack m_futureDs;
  FuturePack m_futureVb;

  /* internal image buffer format scenarios */
 public:
  std::atomic<InputYuvFmt> m_internalYuvFmt;

  virtual ImageFormat getInputYuvFmtDs() const;
  virtual ImageFormat getInputYuvFmtAfbld() const;
  virtual ImageFormat getInputYuvFmtYuvQ() const;
  virtual ImageFormat getInputYuvFmtYuvFull() const;
  virtual ImageFormat getInputYuvFmtYuvBase() const;
  virtual ImageFormat getInputYuvFmtYuvGolden() const;
  virtual ImageFormat getInputYuvFmtYuvMcWorking() const;
  virtual ImageFormat getInputYuvFmtYuvWorking() const;
  virtual ImageFormat getInputYuvFmtYuvBFME() const;
  virtual ImageFormat getInputYuvFmtWeightingTable() const;
  virtual ImageFormat getInputYuvFmtMemcWorking() const;

  /* MFLL operations, user should not invoke these functions directly */
 public:
/**
 *  We make all the jobs with the same prototype: void*. Because we want to make
 * some job threads with job queue to execute these jobs.
 */
#define JOB_VOID intptr_t __arg __attribute__((unused))
  /* doCapture will output N full size RAW and N 1/4 Size YUV */
  virtual enum MfllErr doCapture(JOB_VOID);
  /* Wait until all captured buffers are ready, using BSS to pick the best base
   * frame */
  virtual enum MfllErr doBss(intptr_t intptrframeCount);
  /* After the base frame has been selected, we can encode it to YUV */
  virtual enum MfllErr doEncodeYuvBase(JOB_VOID);
  virtual enum MfllErr doEncodeYuvGolden(JOB_VOID);
  virtual enum MfllErr doEncodeQYuv(void* void_index);
  virtual enum MfllErr doEncodeBfme(void* void_index);
  virtual enum MfllErr doEncodeDs(void* void_index);
  virtual enum MfllErr doEncodeVb(void* void_index);
  virtual enum MfllErr doMsBlending(void* void_index);
  virtual enum MfllErr doMotionEstimation(void* void_index);
  virtual enum MfllErr doMotionCompensation(void* void_index);
  virtual enum MfllErr doBlending(void* void_index);
  virtual enum MfllErr doMixing(JOB_VOID);

  virtual bool decideAISeg();

 public:
  /* Buffer allocations */
  virtual enum MfllErr doAllocRawBuffer(void* void_index);
  virtual enum MfllErr doAllocRrzoBuffer(void* void_index);
  virtual enum MfllErr doAllocQyuvBuffer(void* void_index);
  virtual enum MfllErr doAllocBfmeBuffer(void* void_index);
  virtual enum MfllErr doAllocDsBuffer(void* void_index);
  virtual enum MfllErr doAllocMsbldBuffer(void* void_index);
  virtual enum MfllErr doAllocYuvBase(JOB_VOID);
  virtual enum MfllErr doAllocYuvGolden(JOB_VOID);
  virtual enum MfllErr doAllocYuvWorking(JOB_VOID);
  virtual enum MfllErr doAllocYuvMcWorking(JOB_VOID);
  virtual enum MfllErr doAllocWeighting(void* void_index);
  virtual enum MfllErr doAllocMemcWorking(void* void_index);

  /**
   *  MFLL implementations, we separate interfaces and implementations for
   * derived features
   */
 protected:
  // interfaces
  virtual enum MfllErr do_Init(const MfllConfig_t& cfg);
  // internal
  virtual enum MfllErr do_Capture(JOB_VOID);
  virtual enum MfllErr do_CaptureSingle(void* void_index);
  virtual enum MfllErr do_Bss(intptr_t intptrframeCount);
  virtual enum MfllErr do_EncodeQYuv(void* void_index);
  virtual enum MfllErr do_EncodeBfme(void* void_index);
  virtual enum MfllErr do_EncodeDs(void* void_index);
  virtual enum MfllErr do_EncodeVb(void* void_index);
  virtual enum MfllErr do_MsBlending(void* void_index);
  virtual enum MfllErr do_EncodeYuvBase(JOB_VOID);
  virtual enum MfllErr do_EncodeYuvGolden(JOB_VOID);
  virtual enum MfllErr do_EncodeYuvGoldenDownscale(JOB_VOID);
  virtual enum MfllErr do_MotionEstimation(void* void_index);
  virtual enum MfllErr do_MotionCompensation(void* void_index);
  virtual enum MfllErr do_AISeg(void* void_index);
  // memory related
  virtual enum MfllErr do_AllocRawBuffer(void* void_index);
  virtual enum MfllErr do_AllocRrzoBuffer(void* void_index);
  virtual enum MfllErr do_AllocQyuvBuffer(void* void_index);
  virtual enum MfllErr do_AllocBfmeBuffer(void* void_index);
  virtual enum MfllErr do_AllocDsBuffer(void* void_index);
  virtual enum MfllErr do_AllocMsbldBuffer(void* void_index);
  virtual enum MfllErr do_AllocYuvBase(JOB_VOID);
  virtual enum MfllErr do_AllocYuvGolden(JOB_VOID);
  virtual enum MfllErr do_AllocYuvWorking(JOB_VOID);
  virtual enum MfllErr do_AllocYuvMcWorking(JOB_VOID);
  virtual enum MfllErr do_AllocWeighting(void* void_index);
  virtual enum MfllErr do_AllocMemcWorking(void* void_index);
  enum MfllErr do_AllocAISegWorking();
  /* MFLL sync object operations */
 public:
  static void lockSyncObject(MfllSyncObj_t* pSyncObj);
  static void unlockSyncObject(MfllSyncObj_t* pSyncObj);
  static void syncWaitTrigger(MfllSyncObj_t* pSyncObj);
  static void syncAnnounceTrigger(MfllSyncObj_t* pSyncObj);
  static void syncWaitDone(MfllSyncObj_t* pSyncObj);
  static void syncAnnounceDone(MfllSyncObj_t* pSyncObj);
};      /* class MfllCore */
};      /* namespace mfll */
#endif  // FEATURE_MFNR_CORE_7_2_MFLLCORE_H_
