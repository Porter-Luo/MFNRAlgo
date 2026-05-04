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

#ifndef PIPELINE_HWNODE_JPEGNODE_V2_0_JPEGNODEIMP_H_
#define PIPELINE_HWNODE_JPEGNODE_V2_0_JPEGNODEIMP_H_
//
#include <mtkcam-interfaces/pipeline/hwnode/JpegNode.h>
//
#include <mtkcam-interfaces/utils/debug/Properties.h>
//
#include <mtkcam-core/utils/SImager/ISImager.h>
//
#include <mtkcam-android/utils/metastore/IMetadataProvider.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
//
#include <mtkcam-core/feature/featurePipe/CapturePerfCtrler.h>
#include <mtkcam-core/custom/ExifFactory.h>
#include <mtkcam-core/pipeline/hwnode/BaseNode.h>
#include <mtkcam-core/pipeline/hwnode/JpegNode/utils/Log.h>
#include <mtkcam-interfaces/utils/exif/DebugExifUtils.h>
#include <mtkcam-interfaces/utils/exif/IBaseCamExif.h>
#include <mtkcam-interfaces/utils/exif/StdExif.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
//
#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBufferOps.h>
// tuning utils
#include <mtkcam-interfaces/utils/TuningUtils/FileReadRule.h>
// [Bg service]
#include <mtkcam-interfaces/pipeline/prerelease/IPreReleaseRequest.h>
// NDD
#include <mtkcam-interfaces/utils/ndd/INdd.h>
// Tonemap
#include <mtkcam-interfaces/custom/feature/toneMap/CustomToneMap.h>
//
#include <sys/prctl.h>
#include <sys/resource.h>
//
#include <semaphore.h>
#include <future>
#include <list>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <vector>
// ISP HIDL HEIF
#include "media/NdkMediaMuxer.h"
// JpegR
#include "MTKULTRAHDR.h"

#define JPEG_ENC_WARN_RATIO 0.6
/******************************************************************************
 *
 ******************************************************************************/
#define JPEGTHREAD_NAME ("Cam@Jpeg")
#define THUMBTHREAD_NAME ("Cam@JpegThumb")

//
#define ENABLE_DEBUG_INFO (1)
#define ENABLE_PRERELEASE (0)
#define DBG_BOUND_WIDTH (320)
#define DBG_BOUND_HEIGH (240)

#define CHECK_ERROR(_err_)                          \
  do {                                              \
    MERROR const err = (_err_);                     \
    if (err != 0) {                                 \
      MY_LOGE("err:%d(%s)", err, ::strerror(-err)); \
      return err;                                   \
    }                                               \
  } while (0)

#define EXIFAPP1_MAX_SIZE 65535  // 64K exif appn max data size
#define EXIFHEADER_ALIGN 128

namespace NSCam {
namespace v3 {

using pipeline::BaseNode;
using pipeline::IPipelineFrame;
using pipeline::JpegNode;

using NSCam::TuningUtils::NddData;
using NSCam::TuningUtils::eCategory;
using NSCam::TuningUtils::eModule;
using NSIspTuning::EFeature_T;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CapturePerfCtrler;

using mediatek::ultrahdr::ultrahdr_color_gamut;
using mediatek::ultrahdr::ultrahdr_transfer_function;

class JpegNodeImp;

struct jpeg_params {
  // gps related
  IMetadata::IEntry gpsCoordinates;
  IMetadata::IEntry gpsProcessingMethod;
  IMetadata::IEntry gpsTimestamp;
  //
  MINT32 orientation;
  MUINT8 quality;
  MUINT8 quality_thumbnail;
  MSize size_thumbnail;
  //
  MFLOAT zoomRatio;
  MRect cropRegion;
  //
  MINT32 flipMode;
  MINT32 isFlipped;
  //
  MRect activeArray;
  MBOOL configured;
  MINT32 facing;
  MBOOL rotationEnable;
  //
  MUINT32 dataSpace;
  jpeg_params()
      : gpsCoordinates(),
        gpsProcessingMethod(),
        gpsTimestamp()
        //
        ,
        orientation(0),
        quality(90),
        quality_thumbnail(90),
        size_thumbnail(0, 0)
        //
        ,
        zoomRatio(-1),
        cropRegion(),
        flipMode(0),
        isFlipped(0),
        activeArray(),
        configured(MTRUE),
        facing(0),
        rotationEnable(MFALSE),
        dataSpace(0) {}
};
class encode_frame {
 public:
  std::shared_ptr<IPipelineFrame> const mpFrame;
  MBOOL mbHasThumbnail;
  MBOOL mbSkipParseMeta;
  MBOOL mbSuccess;
  MBOOL mbBufValid;
  MBOOL mbBufferLocked;
  MINT8 miJpegEncType;
  MINT32 mUniqueKey;
  MINT64 mFeature;
  //
  NddData mNddData;
  eCategory mCategory;
  //
  jpeg_params mParams;
  //
  std::shared_ptr<mcam::IImageBuffer> mpJpeg_Main;
  std::shared_ptr<mcam::IImageBuffer> mpJpeg_Thumbnail;
  std::shared_ptr<mcam::IImageBuffer> mpYUV_Main;
  std::shared_ptr<mcam::IImageBuffer> mpYUV_Thumbnail;

  std::shared_ptr<IImageStreamInfo> mpYUV_MainStreamInfo;
  std::shared_ptr<IImageStreamInfo> mpYUV_ThumbStreamInfo;

  //
  StdExif exif;
  bool needExifRotate = true;
  std::shared_ptr<IImageStreamBuffer> mpOutImgStreamBuffer;
  std::shared_ptr<mcam::IImageBufferHeap> mpOutImgBufferHeap;

  size_t thumbnailMaxSize;
  MUINT32 muJpegSwMode;
  char filename[256] = {0};

  // ISP HIDL HEIF
  std::shared_ptr<mcam::IImageBuffer> mpHeifWorkingBuffer;
  std::shared_ptr<mcam::IImageBuffer> mpAppSegmentWorkingBuffer;
  size_t appSegmentBlobSize = 0;
  unsigned int mGridNum = 0;
  AMediaMuxer* mpMediaMuxer = nullptr;
  AMediaFormat* mpMediaFormat = nullptr;
  size_t trackId = 0;
  MINT64 timestamp = 0;

  // JpegR
  std::shared_ptr<mcam::IImageBuffer> mpMainYuvWorkingBuffer;
  std::shared_ptr<mcam::IImageBuffer> mpMainJpegWorkingBuffer;
  std::shared_ptr<mcam::IImageBuffer> mpThumbnailYuvWorkingBuffer;

  encode_frame(std::shared_ptr<IPipelineFrame> const pFrame,
               MBOOL const hasThumbnail,
               MBOOL const skipParse,
               const std::shared_ptr<mcam::IImageBuffer>&
                 heifWorkingBuffer = nullptr,
               const std::shared_ptr<mcam::IImageBuffer>&
                 appSegmentWorkingBuffer = nullptr,
               const std::shared_ptr<mcam::IImageBuffer>&
                 thumbnailYuvWorkingBuffer = nullptr)
      : mpFrame(pFrame),
        mbHasThumbnail(hasThumbnail),
        mbSkipParseMeta(skipParse),
        mbSuccess(MTRUE),
        mbBufValid(MTRUE),
        mbBufferLocked(MFALSE),
        miJpegEncType(-1),
        mUniqueKey(-1),
        mFeature(-1),
        mCategory(NSCam::TuningUtils::eCategory::kCAPTURE),
        mpJpeg_Main(NULL),
        mpJpeg_Thumbnail(NULL),
        mpYUV_Main(NULL),
        mpYUV_Thumbnail(NULL),
        mpYUV_MainStreamInfo(NULL),
        mpYUV_ThumbStreamInfo(NULL),
        mpHeifWorkingBuffer(heifWorkingBuffer),
        mpAppSegmentWorkingBuffer(appSegmentWorkingBuffer),
        mpMainYuvWorkingBuffer(NULL),
        mpMainJpegWorkingBuffer(NULL),
        mpThumbnailYuvWorkingBuffer(thumbnailYuvWorkingBuffer),
        mpOutImgStreamBuffer(NULL),
        mpOutImgBufferHeap(NULL),
        thumbnailMaxSize(0),
        muJpegSwMode(0) {}
};

struct static_info {
  MUINT8 muFacing;  // ref: MTK_LENS_FACING_
  MRect mActiveArray;
  MBOOL mJpegRotationEnable;
  MINT32 mLogLevel;
  MBOOL mThumbDoneFlag;
  MBOOL mDbgInfoEnable;
  MUINT32 muDumpJpegBuffer;
  MUINT32 muDumpYuvBuffer;
  MINT32 mFlip;
  size_t mAppSegmentMaxSize = 0;
  static_info()
      : muFacing(0),
        mActiveArray(),
        mJpegRotationEnable(MFALSE),
        mLogLevel(0),
        mThumbDoneFlag(MFALSE),
        mDbgInfoEnable(MFALSE),
        muDumpJpegBuffer(0),
        muDumpYuvBuffer(0),
        mFlip(0) {}
};

class ExifUtils final {
 public:
  static StdExif::Status updateStdExifParam(MBOOL const& rNeedExifRotate,
                                            MSize const& rSize,
                                            IMetadata* const rpAppMeta,
                                            IMetadata* const rpHalMeta,
                                            jpeg_params const& rParams,
                                            ExifParams& rStdParams,
                                            MINT32 const enableLog);
  static StdExif::Status updateStdExifParam_3A(IMetadata const& rMeta,
                                               IMetadata const& rAppMeta,
                                               ExifParams& rStdParams,
                                               MINT32 const enableLog);
  static StdExif::Status updateStdExifParam_gps(
      IMetadata::IEntry const& rGpsCoordinates,
      IMetadata::IEntry const& rGpsProcessingMethod,
      IMetadata::IEntry const& rGpsTimestamp,
      ExifParams& rStdParams);
  static StdExif::Status updateDebugInfoToExif(IMetadata* const rpHalMeta,
                                               StdExif& exif,
                                               MINT32 const enableLog);
  static StdExif::Status makeExifHeader(
      std::shared_ptr<encode_frame> rpEncodeFrame,
      MINT8* const pOutExif,
      // [IN/OUT] in: exif buf size, out: exif header size
      size_t& rOutExifSize,
      MBOOL needSOI = MTRUE);
};

class Request {
 public:
  Request(std::shared_ptr<IImageStreamInfo>& main,
          std::shared_ptr<IImageStreamInfo>& thumb,
          const std::shared_ptr<IImageStreamInfo>& Jpeg,
          std::shared_ptr<IMetaStreamInfo> pInApp,
          std::shared_ptr<IMetaStreamInfo> pInHal,
          std::shared_ptr<IMetaStreamInfo> pOutApp,
          std::shared_ptr<IPipelineFrame> pFrame,
          MINT32 nodeId,
          const char* nodeName,
          static_info info,
          MBOOL skipParse,
          MBOOL bAppnOnly,
          MSize heicYuvSize)
      : mpInMainImageStreamBuffer(NULL),
        mpInThumbImageStreamBuffer(NULL),
        mpOutJpegImageStreamBuffer(NULL),
        mpOutThumbImageStreamBuffer(NULL),
        mpInHalMetaStreamBuffer(NULL),
        mpInAppMetaStreamBuffer(NULL),
        mpOutAppMetaStreamBuffer(NULL),
        mbIsEncodeJpegError(MFALSE),
        mbIsEncodePreRelease(MFALSE),
        mpHeifWorkingBuffer(NULL),
        mpAppSegmentWorkingBuffer(NULL),
        mpMainYuvWorkingBuffer(NULL),
        mpMainJpegWorkingBuffer(NULL),
        mpThumbnailYuvWorkingBuffer(NULL),
        mpMainStreamInfo(main),
        mpThumbStreamInfo(thumb),
        mpJpegStreamInfo(Jpeg),
        mpInMainImageBuffer(NULL),
        mpInThumbImageBuffer(NULL),
        mpOutJpegImageBuffer(NULL),
        mpOutThumbImageBuffer(NULL),
        mpInAppMeta(pInApp),
        mpInHalMeta(pInHal),
        mpOutAppMeta(pOutApp),
        mInAppMeta(NULL),
        mInHalMeta(NULL),
        mOutAppMeta(NULL),
        mpEncodeFrame(NULL),
        mpFrame(pFrame),
        mNodeId(nodeId),
        mNodeName(nodeName),
        mUniqueKey(-1),
        mFrameNumber(-1),
        mRequestNumber(-1),
        mFreeMemoryMBytes(-1),
        mInfo(info),
        mbSkipParseMeta(skipParse),
        mbAppnOnly(bAppnOnly),
        mHeicYuvSize(heicYuvSize) {}

  ~Request() {}

  // get image & meta and lock
  MERROR lockMeta();

  MERROR lockInImg();

  MERROR lockOutImg();

  // unlock image & meta
  MERROR unlock();

  // prepare encode frame & parse the metadata
  MERROR prepareMeta();

  MERROR prepareExif();

  // get Encode frame for Jpeg encode bitStream
  std::shared_ptr<encode_frame>& getEncodeFrame() { return mpEncodeFrame; }

  IMetadata* getHalMeta() { return mInHalMeta; }

  IMetadata* getAppMeta() { return mInAppMeta; }

  IMetadata* getResultMeta() { return mOutAppMeta; }

  MVOID updateMetadata(jpeg_params& rParams);

  MVOID setWorkingBuffer(const std::shared_ptr<mcam::IImageBuffer>&
                           heifWorkingBuffer = nullptr,
                         const std::shared_ptr<mcam::IImageBuffer>&
                           appSegmentWorkingBuffer = nullptr,
                         const std::shared_ptr<mcam::IImageBufferHeap>&
                           mainYuvWorkingBufferHeap = nullptr,
                         const std::shared_ptr<mcam::IImageBufferHeap>&
                           mainJpegWorkingBufferHeap = nullptr,
                         const std::shared_ptr<mcam::IImageBuffer>&
                           thumbnailYuvWorkingBuffer = nullptr);

 private:
  MERROR getInImageBuffer(std::shared_ptr<IPipelineFrame> const& pFrame,
                          StreamId_T const streamId,
                          std::shared_ptr<IImageStreamBuffer>& rpStreamBuffer,
                          std::shared_ptr<mcam::IImageBuffer>& rpImageBuffer,
                          std::shared_ptr<IImageStreamInfo>& rpImageStreamInfo);
  MERROR getOutJpegImageBuffer(
      std::shared_ptr<IPipelineFrame> const& pFrame,
      StreamId_T const streamId,
      std::shared_ptr<IImageStreamBuffer>& rpStreamBuffer,
      std::shared_ptr<mcam::IImageBuffer>& rpImageBuffer,
      std::shared_ptr<encode_frame>& rpEncodeFrame,
      std::shared_ptr<mcam::IImageBufferHeap>& rpImageBufferHeap);
  MERROR getOutThumbImageBuffer(
      StreamId_T const streamId,
      std::shared_ptr<encode_frame> const& rpEncodeFrame,
      std::shared_ptr<mcam::IImageBufferHeap> const& rpImageBufferHeap,
      std::shared_ptr<mcam::IImageBuffer>& rpImageBuffer /*out*/);
  MERROR getMetadataBuffer(std::shared_ptr<IPipelineFrame> const& pFrame,
                           StreamId_T const streamId,
                           std::shared_ptr<IMetaStreamBuffer>& rpStreamBuffer,
                           IMetadata*& rpMetadata);
  MERROR returnMetadataBuffer(std::shared_ptr<IPipelineFrame> const& pFrame,
                              StreamId_T const streamId,
                              std::shared_ptr<IMetaStreamBuffer> rpStreamBuffer,
                              IMetadata* rpMetadata,
                              MBOOL success = MTRUE);
  MERROR returnImageBuffer(std::shared_ptr<IPipelineFrame> const& pFrame,
                    StreamId_T const streamId,
                    std::shared_ptr<IImageStreamBuffer>& rpStreamBuffer,
                    std::shared_ptr<mcam::IImageBuffer> rpImageBuffer,
                    std::shared_ptr<mcam::IImageBuffer> rpImageBuffer2 = NULL);
  MBOOL isInImageStream(StreamId_T const streamId) const;
  MBOOL isInMetaStream(StreamId_T const streamId) const;
  MERROR acquireImageBuffer(MUINT32 const frameNo,
                            StreamId_T const streamId,
                            IStreamBufferSet& rStreamBufferSet,
                            std::shared_ptr<IImageStreamBuffer>& rpStreamBuffer,
                            MBOOL acquire = MTRUE);
  MERROR acquireMetaBuffer(MUINT32 const frameNo,
                           StreamId_T const streamId,
                           IStreamBufferSet& rStreamBufferSet,
                           std::shared_ptr<IMetaStreamBuffer>& rpStreamBuffer,
                           MBOOL acquire = MTRUE);
  MVOID getJpegParams(IMetadata* pMetadata_request, jpeg_params& rParams) const;
  MVOID unlockImage(std::shared_ptr<IImageStreamBuffer>& rpStreamBuffer,
                    std::shared_ptr<mcam::IImageBuffer>& rpImageBuffer);

 public:
  std::shared_ptr<IImageStreamBuffer> mpInMainImageStreamBuffer;
  std::shared_ptr<IImageStreamBuffer> mpInThumbImageStreamBuffer;
  std::shared_ptr<IImageStreamBuffer> mpOutJpegImageStreamBuffer;
  std::shared_ptr<IImageStreamBuffer> mpOutThumbImageStreamBuffer;
  std::shared_ptr<IMetaStreamBuffer> mpInHalMetaStreamBuffer;
  std::shared_ptr<IMetaStreamBuffer> mpInAppMetaStreamBuffer;
  std::shared_ptr<IMetaStreamBuffer> mpOutAppMetaStreamBuffer;
  MBOOL mbIsEncodeJpegError;
  MBOOL mbIsEncodePreRelease;
  // ISP HIDL HEIF
  std::shared_ptr<mcam::IImageBuffer> mpHeifWorkingBuffer;
  std::shared_ptr<mcam::IImageBuffer> mpAppSegmentWorkingBuffer;
  // JpegR
  std::shared_ptr<mcam::IImageBuffer> mpMainYuvWorkingBuffer;
  std::shared_ptr<mcam::IImageBuffer> mpMainJpegWorkingBuffer;
  std::shared_ptr<mcam::IImageBuffer> mpThumbnailYuvWorkingBuffer;

 private:
  std::shared_ptr<IImageStreamInfo> mpMainStreamInfo;
  std::shared_ptr<IImageStreamInfo> mpThumbStreamInfo;
  std::shared_ptr<IImageStreamInfo> mpJpegStreamInfo;
  std::shared_ptr<mcam::IImageBuffer> mpInMainImageBuffer;
  std::shared_ptr<mcam::IImageBuffer> mpInThumbImageBuffer;
  std::shared_ptr<mcam::IImageBuffer> mpOutJpegImageBuffer;
  std::shared_ptr<mcam::IImageBuffer> mpOutThumbImageBuffer;
  std::shared_ptr<mcam::IImageBufferHeap> mpMainYuvWorkingBufferHeap;
  std::shared_ptr<mcam::IImageBufferHeap> mpMainJpegWorkingBufferHeap;
  std::shared_ptr<IMetaStreamInfo> mpInAppMeta;
  std::shared_ptr<IMetaStreamInfo> mpInHalMeta;
  std::shared_ptr<IMetaStreamInfo> mpOutAppMeta;
  IMetadata* mInAppMeta;
  IMetadata* mInHalMeta;
  IMetadata* mOutAppMeta;
  std::shared_ptr<encode_frame> mpEncodeFrame;
  std::shared_ptr<IPipelineFrame> mpFrame;
  MINT32 mNodeId;
  const char* mNodeName;
  MINT32 mUniqueKey;
  MINT32 mFrameNumber;
  MINT32 mRequestNumber;
  MINT32 mFreeMemoryMBytes;
  static_info mInfo;
  MBOOL mbSkipParseMeta;
  MBOOL mbAppnOnly;
  MSize mHeicYuvSize;
};

class jpeg_frame {
 public:
  std::shared_ptr<IPipelineFrame> const m_pFrame;
  MBOOL m_bHasThumbnail;
  std::shared_ptr<IImageStreamBuffer> m_pOutJpeg_ImgStreamBuffer;
  std::shared_ptr<mcam::IImageBufferHeap> m_pOutJpeg_ImgBufferHeap;

  std::shared_ptr<IImageStreamBuffer> m_pInYuv_ImgStreamBuffer;
  std::shared_ptr<IImageStreamBuffer> m_pInThumbYuv_ImgStreamBuffer;
  std::shared_ptr<IMetaStreamBuffer> m_pInMetaStream_Request;
  std::shared_ptr<IMetaStreamBuffer> m_pInMetaStream_Hal;
  std::shared_ptr<IMetaStreamBuffer> m_pOutMetaStream_Result;

  std::shared_ptr<IMetaStreamInfo> m_pInHalMeta;

  MINT32 m_NodeId;

  std::vector<Request> m_vReqList;
  std::vector<std::thread> m_vReqEncodeThreads;

  //
  explicit jpeg_frame(std::shared_ptr<IPipelineFrame> const pFrame)
      : m_pFrame(pFrame),
        m_bHasThumbnail(MFALSE),
        m_pOutJpeg_ImgStreamBuffer(NULL),
        m_pOutJpeg_ImgBufferHeap(NULL),
        m_pInYuv_ImgStreamBuffer(NULL),
        m_pInThumbYuv_ImgStreamBuffer(NULL),
        m_pInMetaStream_Request(NULL),
        m_pInMetaStream_Hal(NULL),
        m_pOutMetaStream_Result(NULL),
        m_pInHalMeta(NULL),
        m_NodeId(0) {}
};

static void extractRequestLoop(JpegNodeImp& jpg);
static void onProcessRequest(JpegNodeImp& jpg, Request& req);
static void waitJpegEncodeReqDone(JpegNodeImp& jpg);

class JpegNodeImp : public BaseNode, public JpegNode {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Implementations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  //// Definitions.
  typedef std::shared_ptr<IPipelineFrame> QueNode_T;
  typedef std::list<QueNode_T> Que_T;

 public:  //// Operations.
  JpegNodeImp();

  ~JpegNodeImp();

  virtual MERROR config(JpegNode::ConfigParams const& rParams);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IPipelineNode Interface.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  //// Operations.
  virtual MERROR init(JpegNode::InitParams const& rParams);

  virtual MERROR uninit();

  virtual MERROR flush();

  virtual MERROR flush(std::shared_ptr<IPipelineFrame> const& pFrame);

  virtual MERROR queue(std::shared_ptr<IPipelineFrame> pFrame);
  MVOID encodeThumbnailJpeg(const std::shared_ptr<encode_frame>& pEncodeFrame);
  MVOID processJpeg(std::shared_ptr<IPipelineFrame>& pFrame, JpegNodeImp& jpg);

  MVOID processJpegAppSegments(std::shared_ptr<IPipelineFrame>& pFrame,
                               JpegNodeImp& jpg);

 protected:  //// Operations.
  MERROR mapRequest(std::shared_ptr<IPipelineFrame>& rpFrame,
                    std::vector<Request>& reqList,
                    static_info& info);
  MERROR verifyConfigParams(ConfigParams const& rParams) const;

  MVOID waitForRequestDrained();

  MBOOL isInMetaStream(StreamId_T const streamId) const;

  MBOOL isInImageStream(StreamId_T const streamId) const;

  MVOID encodeMainJpeg(std::shared_ptr<encode_frame>& pEncodeFrame);
  MVOID encodeExif(std::shared_ptr<encode_frame>& pEncodeFrame);
  MVOID dumpNDD(const std::shared_ptr<encode_frame>&, mcam::IImageBuffer*);

 private:  //// to sync main yuv & thumbnail yuv
  typedef std::shared_ptr<jpeg_frame> QueFrameNode_T;
  typedef std::list<QueFrameNode_T> QueJpegFrame_T;

  friend void extractRequestLoop(JpegNodeImp& jpg);

  friend void onProcessRequest(JpegNodeImp& jpg, Request& req);

  // wait jpeg encoder done
  friend void waitJpegEncodeReqDone(JpegNodeImp& jpg);

  MVOID finalizeEncodeFrame(std::shared_ptr<IPipelineFrame>& rpFrame);
  MERROR errorHandle(std::shared_ptr<IPipelineFrame> const& pFrame);
  MERROR getBufferAndLock(std::shared_ptr<IPipelineFrame> const& pFrame,
                 StreamId_T const streamId,
                 std::shared_ptr<IImageStreamBuffer>& rpStreamBuffer,
                 std::shared_ptr<mcam::IImageBufferHeap>& rpImageBufferHeap,
                 std::shared_ptr<mcam::IImageBuffer>& rpImageBuffer,
                 MBOOL isIn);
  MERROR returnBuffer(std::shared_ptr<IPipelineFrame> const& pFrame,
                      std::shared_ptr<IImageStreamBuffer>& rpStreamBuffer,
                      std::shared_ptr<mcam::IImageBuffer>& rpImageBuffer);
  MERROR checkBufferAvailable(std::shared_ptr<IPipelineFrame> const& pFrame,
                              StreamId_T const streamId);
  // Working Buffer
  void deinitWorkingBufferThread();
  void initWorkingBuffer(
      const mcam::IImageBufferAllocator::ImgParam& imgParam,
      const char* bufferName,
      std::shared_ptr<mcam::IImageBuffer>& buffer);
  void deinitWorkingBuffer(const std::shared_ptr<mcam::IImageBuffer>& buffer);

  // ISP HIDL HEIF
  void processHeif(const std::shared_ptr<encode_frame>& pEncodeFrame);
  void processAppSegment(const std::shared_ptr<encode_frame>& pEncodeFrame);
  void processBitstream(
      const std::shared_ptr<encode_frame>& pEncodeFrame,
      const unsigned char* bitstreamBuffer,
      const unsigned char* gridInfo);
  void processCompleteFrame(const std::shared_ptr<encode_frame>& pEncodeFrame,
      int fd);
  void lockOutJpeg(
      IStreamBufferSet& streamBufferSet,
      std::shared_ptr<IImageStreamBuffer>& outStreamBuffer,
      std::shared_ptr<IImageBufferHeap>& outImageBufferHeap);
  void unlockOutJpeg(
      const std::shared_ptr<IImageStreamBuffer>& outStreamBuffer,
      const std::shared_ptr<IImageBufferHeap>& outImageBufferHeap);
  void setupMediaFormat(encode_frame& frame, AMediaFormat& mediaFormat);

  // JpegR
  bool toneMap(const std::shared_ptr<encode_frame>& pEncodeFrame);
  void encodeRecoveryMap(const std::shared_ptr<encode_frame>& pEncodeFrame);
  void encodeJpegR(const std::shared_ptr<encode_frame>& pEncodeFrame);
  ultrahdr_color_gamut mapColorGamut(mcam::Dataspace colorSpace);
  ultrahdr_transfer_function mapTransferFunction(mcam::Dataspace colorSpace);

 protected:  //// hw related
  class my_encode_params {
   public:
    // buffer
    mcam::IImageBuffer* pSrc;
    mcam::IImageBuffer* pDst;

    // settings
    MUINT32 mTransform;
    MRect crop;
    MUINT32 isSOI;
    MUINT32 quality;
    MUINT32 codecType;
    MINT32 frameNo;
    MINT32 requestNo;
    size_t bsOffset;
    my_encode_params()
        : pSrc(NULL),
          pDst(NULL),
          mTransform(0),
          crop(),
          isSOI(0),
          quality(0),
          codecType(0),
          bsOffset(0),
          frameNo(-1),
          requestNo(-1) {}
  };

  MERROR hardwareOps_encode(my_encode_params const& rParams);

 protected:  //// Data Members. (Config)
  mutable std::mutex mConfigLock;
  // meta
  std::shared_ptr<IMetaStreamInfo> mpInAppMeta;
  std::shared_ptr<IMetaStreamInfo> mpInHalMeta_capture;
  std::shared_ptr<IMetaStreamInfo> mpInHalMeta_streaming;
  std::vector<std::shared_ptr<IMetaStreamInfo>> mvInHalMeta;
  std::vector<std::shared_ptr<IMetaStreamInfo>> mvInAppMeta;
  std::shared_ptr<IMetaStreamInfo> mpOutMetaStreamInfo_Result;
  std::unordered_map<int, std::shared_ptr<IMetaStreamInfo>> mHalMetaMap;

  // image
  std::shared_ptr<IImageStreamInfo> mpInYuv_main;
  std::shared_ptr<IImageStreamInfo> mpInYuv_thumbnail;
  std::shared_ptr<IImageStreamInfo> mpInAppYuv_main;
  std::shared_ptr<IImageStreamInfo> mpOutJpeg;
  std::shared_ptr<IImageStreamInfo> mpOutJpegAppSegments;
  std::shared_ptr<IImageStreamInfo> mpOutInternalJpeg;

  // ISP HIDL HEIF & JpegR
  struct WorkingBuffer {
    std::shared_ptr<mcam::IImageBuffer> mpHeifWorkingBuffer;
    std::shared_ptr<mcam::IImageBuffer> mpAppSegmentWorkingBuffer;
    std::shared_ptr<mcam::IImageBuffer> mpThumbnailYuvWorkingBuffer;
  };
  std::vector<WorkingBuffer> mvWorkingBuffer;
  std::thread mWorkingBufferThread;
  mutable std::once_flag mWorkingBufferThreadFlag;
  mutable std::once_flag mThumbnailWorkingBufferFlag;
  static constexpr size_t mWorkingBufferNum = 1;
  mutable std::mutex mWorkingBufferLock;
  std::condition_variable mWorkingBufferCV;
  bool mEnableDumpHeif = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.dump.JpegNode.heif", 0);
  std::shared_ptr<mcam::IImageBufferHeap> mpMainYuvWorkingBufferHeap;
  std::shared_ptr<mcam::IImageBufferHeap> mpMainJpegWorkingBufferHeap;

 protected:  // Data Members (Request)
  std::vector<std::shared_ptr<IImageStreamInfo>> mvInYuv_main;
  std::vector<std::shared_ptr<IImageStreamInfo>> mvInYuv_thumbnail;
  std::shared_ptr<IImageStreamInfo> mpOutJpeg_r;
  std::shared_ptr<IImageStreamBuffer> mOutputJpegStreamBuf;

 protected:  //// Data Members. (Request Queue)
  mutable std::mutex mRequestQueueLock;
  sem_t mRequestQueueCond;
  sem_t mbRequestDrainedCond;  // encode current request busy
  Que_T mRequestQueue;
  MBOOL mbRequestDrained;  // TRUE: no encoding request, can flush directly
  MBOOL mbRequestExit;

  MBOOL mbRequestDequeSuspend;
  sem_t mbRequestDequeSuspendCond;
  QueJpegFrame_T mJpegFrameQueue;
  mutable std::mutex mEncFrameQueueLock;
  MUINT32 mInQueuePreReleaseRequestNum;
  MBOOL mIsPreReleaseRequest;
  MUINT32 mPropPreReleaseMode;
  MBOOL mIsPreReleaseEnable;
  MBOOL mbAppnOnly;
  MSize mHeicYuvSize;
  MBOOL mIsIspHidlHeif = MFALSE;
  MUINT32 mGridInfoOffset;
  MBOOL mIsJpegR = MFALSE;
  std::shared_ptr<jpeg_frame> mpJpegFrame;
  std::shared_ptr<CapturePerfCtrler> mpCtrler = nullptr;

  // for request async encode
  sem_t mReqNewTriggerEncodeCond;
  sem_t mReqWaitDoneQueueStillFreeCond;
  sem_t mReqWaitDoneQueueIdleCond;
  MBOOL mIsAsyncWaitEncodeReqEnable;
  MUINT32 mJpegAsyncWaitEncodeReqLevel;
  QueJpegFrame_T mJpegWaitDoneQueue;
  mutable std::mutex mWaitDoneQueueLock;
  MUINT32 mPropJpegAsyncMode;
  MUINT32 mPropJpegSwMode;

 private:  //// Threads
  std::future<void> mWorkerThread;
  std::future<void> mReqEncodeThread;

 private:  // static infos
  static_info info;

 private:  // JpegR
  std::future<void> mInitJpegRCodecStatus;
  std::future<void> mRecoveryMapAsyncStatus;
  mediatek::ultrahdr::MTKULTRAHDR* mJpegRCodec;
};
};      // namespace v3
};      // namespace NSCam
#endif  // PIPELINE_HWNODE_JPEGNODE_V2_0_JPEGNODEIMP_H_
