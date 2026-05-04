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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_FEATUREPIPE_ICAPTUREFEATUREPIPE_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_FEATUREPIPE_ICAPTUREFEATUREPIPE_H_
//
#include <memory>
#include <string>
#include <vector>
//
#include "mtkcam-core/feature/featurePipe/util/VarMap.h"
#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-interfaces/feature/stereo/StereoCamEnum.h"
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

class ICaptureFeatureRequest;
class RequestCallback;

class ICaptureFeaturePipe {
 public:
  enum eUsageMode {
    USAGE_TIME_SHARING,
    USAGE_FULL,
  };

  class UsageHint {
   public:
    UsageHint();
    explicit UsageHint(eUsageMode mode);

    eUsageMode mMode = USAGE_FULL;
    MUINT32 mDualMode = 0;
    MUINT64 mSupportedScenarioFeatures = ~0;
    MINT32 mPluginUniqueKey = 0;
    MBOOL mIsHidlIsp = MFALSE;
    MBOOL mIsCustomNode = MFALSE;
    IMetadata mAppSessionMeta;
  };

 public:
  // interface for PipelineNode

  static std::shared_ptr<ICaptureFeaturePipe> createInstance(
      const UsageHint& usageHint,
      const std::vector<MUINT32>& sensorList,
      const CameraInfoMapT& cameraInfoMap);

  virtual MVOID init() = 0;

  virtual MVOID uninit() = 0;

  virtual MERROR enque(std::shared_ptr<ICaptureFeatureRequest>) = 0;

  virtual MVOID abort(std::shared_ptr<ICaptureFeatureRequest>) = 0;

  virtual MVOID setCallback(std::shared_ptr<RequestCallback>) = 0;

  virtual MBOOL flush() = 0;

  virtual std::string getStatus() = 0;

  virtual std::shared_ptr<ICaptureFeatureRequest> acquireRequest() = 0;

  virtual MVOID releaseRequest(std::shared_ptr<ICaptureFeatureRequest>) = 0;

  virtual ~ICaptureFeaturePipe() {}

 protected:
  ICaptureFeaturePipe() {}
};

enum CaptureBufferID {
  BID_MAN_IN_START,
  BID_MAN_IN_FULL = BID_MAN_IN_START,
  BID_MAN_IN_FULL_ME,  /*In HDR usecase, Mid Exposure(ME)*/
  BID_MAN_IN_FULL_SE,  /*In HDR usecase, Short Exposure(SE)*/
  BID_MAN_IN_RSZ,
  BID_MAN_IN_CAMSV_QBIN_RAW,
  BID_MAN_IN_CAP_YUV,
  BID_MAN_IN_YUV,
  BID_MAN_OUT_START,
  BID_MAN_OUT_YUV00 = BID_MAN_OUT_START,
  BID_MAN_OUT_YUV01,
  BID_MAN_OUT_YUV02,
  BID_MAN_OUT_JPEG,
  BID_MAN_OUT_POSTVIEW,
  BID_MAN_OUT_THUMBNAIL,
  BID_MAN_OUT_AISEG_MAP_YUV,
  BID_MAN_OUT_ENC_JPEG,
  BID_MAN_OUT_CLEAN,
  BID_MAN_OUT_DEPTH,
  BID_MAN_OUT_BOKEH,
  BID_MAN_OUT_RAW,
  BID_MAN_OUT_RAW_ME,  /*In HDR usecase, Mid Exposure(ME)*/
  BID_MAN_OUT_RAW_SE,  /*In HDR usecase, Short Exposure(SE)*/
  BID_SUB_IN_START,
  BID_SUB_IN_FULL = BID_SUB_IN_START,
  BID_SUB_IN_FULL_ME,  /*In HDR usecase, Mid Exposure(ME)*/
  BID_SUB_IN_FULL_SE,  /*In HDR usecase, Short Exposure(SE)*/
  BID_SUB_IN_RSZ,
  BID_SUB_IN_YUV,
  BID_SUB_IN_CAP_YUV,
  BID_SUB_OUT_START,
  BID_SUB_OUT_YUV00 = BID_SUB_OUT_START,
  BID_SUB_OUT_YUV01,
  NUM_OF_BUFFER,
  NULL_BUFFER = 0xFF,
};

enum CaptureMetadataID {
  MID_MAN_IN_P1_DYNAMIC,
  MID_MAN_IN_APP,
  MID_MAN_IN_HAL,
  MID_MAN_OUT_APP,
  MID_MAN_OUT_HAL,
  MID_SUB_IN_P1_DYNAMIC,
  MID_SUB_IN_HAL,
  MID_SUB_OUT_APP,
  MID_SUB_OUT_HAL,
  NUM_OF_METADATA,
  NULL_METADATA = 0xFF,
};

enum CaptureFeatureFeatureID {
  FID_REMOSAIC,
  FID_ABF,
  FID_NR,
  FID_AINR,
  FID_MFNR,
  FID_FB,
  FID_HDR,
  FID_DEPTH,
  FID_BOKEH,
  FID_FUSION,
  FID_FUSION_ZOOM,
  FID_CZ,
  FID_DRE,
  FID_HFG,
  FID_DCE,
  FID_DSDN,
  FID_FB_3RD_PARTY,
  FID_MFNR_3RD_PARTY,
  FID_HDR_3RD_PARTY,
  FID_HDR2_3RD_PARTY,
  FID_DEPTH_3RD_PARTY,
  FID_BOKEH_3RD_PARTY,
  FID_FUSION_3RD_PARTY,
  FID_PUREBOKEH_3RD_PARTY,
  FID_FUSION_ZOOM_3RD_PARTY,
  FID_RELIGHTING_3RD_PARTY,
  FID_AIHDR,
  FID_CSHOT,
  FID_ZSDHDR_3RD_PARTY,
  FID_AISHUTTER2,
  NUM_OF_FEATURE,
  NULL_FEATURE = 0xFF,
};

enum CaptureFeatureParameterID {
  PID_REQUEST_NUM,
  PID_FRAME_NUM,
  PID_FRAME_INDEX,
  PID_FRAME_COUNT,
  PID_MAIN_FRAME,
  PID_ENABLE_MFB,
  PID_ENABLE_HDR,
  PID_ENABLE_NEXT_CAPTURE,
  PID_ENABLE_PRERELEASE,
  PID_CSHOT_REQUEST,
  NUM_OF_PARAMETER,
};

enum CaptureStatus {
  CAP_OK = 0,
  CAP_UNKNOWN_ERROR = (-2147483647 - 1),  // INT32_MIN value
  CAP_BAD_VALUE = -EINVAL,
  CAP_INVALID_OPERATION = -ENOSYS,
};

typedef MUINT8 BufferID_T;
typedef MUINT8 MetadataID_T;
typedef MUINT8 FeatureID_T;
typedef MUINT8 ParameterID_T;

class MetadataHandle {
 public:
  /*
   * Acquire the pointer of locked metadata
   *
   * @return the pointer of metadata
   */
  virtual MERROR acquire() = 0;

  virtual NSCam::IMetadata* native() = 0;
  /*
   * Release the metadata to the caller
   */
  virtual void release(MBOOL bStatus) = 0;

  virtual ~MetadataHandle(){}
};

class BufferHandle {
 public:
  /*
   * Acquire the pointer of locked image buffer
   *
   * @param[in] usage: the buffer usage
   * @return the pointer of image buffer
   */
  virtual MERROR acquire(MINT usage = mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE |
                                      mcam::eBUFFER_USAGE_SW_READ_OFTEN) = 0;

  virtual mcam::IImageBuffer* native() = 0;

  virtual std::vector<mcam::IImageBuffer*> nativeMulti() = 0;

  virtual MBOOL isMulti() = 0;

  /*
   * Release the metadata to the caller
   */
  virtual void release(MBOOL bStatus) = 0;

  virtual MUINT32 getTransform() = 0;

  virtual ~BufferHandle(){}
};

class ICaptureFeatureRequest {
 public:
  virtual ~ICaptureFeatureRequest() {}
  /*
   * Add a buffer handle into request
   *
   * @param[in] buffer Id: the named buffer
   * @param[in] buffer handle: the buffer handle
   */
  virtual MVOID addBuffer(BufferID_T, std::shared_ptr<BufferHandle>) = 0;

  virtual std::shared_ptr<BufferHandle> getBuffer(BufferID_T) = 0;

  virtual MVOID addParameter(ParameterID_T, MINT32) = 0;

  virtual MINT32 getParameter(ParameterID_T, MBOOL isGetCross = MTRUE) = 0;

  /*
   * Add a metadata handle into request
   *
   * @param[in] metadata Id: the named metadata
   * @param[in] metadata handle: the metadata handle
   */
  virtual MVOID addMetadata(MetadataID_T, std::shared_ptr<MetadataHandle>) = 0;

  virtual std::shared_ptr<MetadataHandle> getMetadata(MetadataID_T) = 0;
  /*
   * Apply a feature into output result
   *
   * @param[in] feature Id: the named feature
   */
  virtual MVOID addFeature(FeatureID_T) = 0;

  virtual MVOID setSensorIndex(MINT32, MINT32, MINT32) = 0;
  virtual MVOID setIsPhysicalStream(MBOOL) = 0;
  virtual MVOID setColorSpace(mcam::Dataspace) = 0;

  virtual MINT32 getRequestNo() = 0;
  virtual MINT32 getFrameNo(MBOOL isGetCross = MTRUE) = 0;
  virtual MBOOL detachResourceItems() = 0;
  virtual MVOID waitInference() = 0;
  virtual std::string getStatus(std::string& strDispatch) = 0;
  virtual std::string getFeatureString() = 0;

 private:
};

class RequestCallback {
 public:
  /*
   * ready to accept the next request to process
   *
   * @param[in] req: the request pointer
   * @param[in] paritalMeta: early callback partial result metadata
   */
  virtual void onMetaResultAvailable(std::shared_ptr<ICaptureFeatureRequest>,
                                     IMetadata*) = 0;

  /*
   * ready to accept the next request to process
   *
   * @param[in] req: the request pointer
   */
  virtual void onContinue(std::shared_ptr<ICaptureFeatureRequest>) = 0;

  /*
   * Cancel a request which have sent to plugin successfully
   * Should be notified of aborted or restored while abort a request
   *
   * @param[in] req: the request pointer
   */
  virtual void onAborted(std::shared_ptr<ICaptureFeatureRequest>) = 0;

  /*
   * Restore a cancelled request which has call abort() to plugin
   * Should be notified of aborted or restored while abort a request.
   * It represents the aborted request could be finished later, and
   * must call onCompleted() afther the restored request is finished.
   *
   * @param[in] req: the request pointer
   */
  virtual void onRestored(std::shared_ptr<ICaptureFeatureRequest>) = 0;

  /*
   * Notify a completed result and request result
   *
   * @param[in] req: the request pointer
   * @param[in] err: result status
   */
  virtual void onCompleted(std::shared_ptr<ICaptureFeatureRequest>, MERROR) = 0;

  /*
   * Notify to apply release
   *
   * @param[in] req: the request pointer
   */
  virtual void onNotifyRelease(std::shared_ptr<ICaptureFeatureRequest>) = 0;

  virtual ~RequestCallback(){}
};

// Define for MTK_FEATURE_CAPTURE_FACE_INFO
#define FD_INFO_GROUP_SIZE 15
struct FDInfoGroup {
  struct FDInfo {
    MINT32 pos_x = 0;
    MINT32 pos_y = 0;
    MINT32 pos_z = 0;
    /*
     * The rect represents fd rectangle in sensor size.
     * If your feature use IMGO buffer from P1, please use rect_in_tg.
     * If yout feature use YUV buffer after P2A, the YUV would be FOV cropped
     * under VSDOF case. In this case, use rect_in_pipe would be better.
     * Excep for VSDOF, rect_in_tg is equal to rect_in_pipe.
     */
    MRect rect_in_tg = MRect(MPoint(0, 0), MSize(0, 0));
    MRect rect_in_pipe = MRect(MPoint(0, 0), MSize(0, 0));
  };
  MUINT32 fd_cnt = 0;
  MINT64 frame_ts = 0;
  MINT64 fd_ts = 0;
  struct FDInfo fd[FD_INFO_GROUP_SIZE];
};

};  // namespace NSCapture
};  // namespace NSFeaturePipe
};  // namespace NSCamFeature
};  // namespace NSCam

#undef MAKE_FEATURE_MASK_FUNC

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_FEATUREPIPE_ICAPTUREFEATUREPIPE_H_
