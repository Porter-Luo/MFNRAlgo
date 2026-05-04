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

#ifndef THIRDPARTY_MTK_S_TPI_UT_S_TPI_UT_H_
#define THIRDPARTY_MTK_S_TPI_UT_S_TPI_UT_H_

#include <string>
#include <vector>
#include <map>

#include "mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"

using NSCam::eImgFmt_NV21;
using NSCam::eImgFmt_NV12;
using NSCam::eImgFmt_YUV_P010;
using NSCam::eImgFmt_YVU_P010;
using mcam::IImageBuffer;
using NSCam::MRect;
using NSCam::MRectF;
using NSCam::IMetadata;
using NSCam::MSize;
using NSCam::NSPipelinePlugin::BufferHandle;
using NSCam::NSPipelinePlugin::BufferSelection;
using NSCam::NSPipelinePlugin::eBufCap_HW_ONLY;
using NSCam::NSPipelinePlugin::eJoinEntry_S_PRE_YUV;
using NSCam::NSPipelinePlugin::eJoinImageID_DEFAULT;
using NSCam::NSPipelinePlugin::eJoinImageID_MAIN1;
using NSCam::NSPipelinePlugin::eJoinImageID_MAIN2;
using NSCam::NSPipelinePlugin::eJoinImageID_MAIN3;
using NSCam::NSPipelinePlugin::eJoinImageID_EXT1;
using NSCam::NSPipelinePlugin::eJoinImageID_EXT2;
using NSCam::NSPipelinePlugin::eJoinImageID_EXT3;
using NSCam::NSPipelinePlugin::eJoinImageID_FULL1;
using NSCam::NSPipelinePlugin::eJoinImageID_FULL2;
using NSCam::NSPipelinePlugin::eJoinImageID_FULL3;
using NSCam::NSPipelinePlugin::eJoinQueueCmd_PUSH;
using NSCam::NSPipelinePlugin::eJoinQueueCmd_PUSH_POP;
using NSCam::NSPipelinePlugin::eJoinQueueCmd_FLUSH;
using NSCam::NSPipelinePlugin::eSelStage_CFG;
using NSCam::NSPipelinePlugin::Interceptor;
using NSCam::NSPipelinePlugin::Join;
using NSCam::NSPipelinePlugin::JoinImageID;
using NSCam::NSPipelinePlugin::JoinImageInfo;
using NSCam::NSPipelinePlugin::JoinPlugin;
using NSCam::NSPipelinePlugin::PipelinePlugin;
using NSCam::NSPipelinePlugin::PluginRegister;
using NSCam::Utils::Properties::property_get_bool;
using NSCam::Utils::Properties::property_get_int32;

typedef JoinPlugin::SessionParam SessionParam;
typedef JoinPlugin::ConfigParam ConfigParam;
typedef JoinPlugin::Property Property;
typedef JoinPlugin::Selection Selection;
typedef JoinPlugin::Request::Ptr RequestPtr;
typedef JoinPlugin::RequestCallback::Ptr RequestCallbackPtr;


class TPI_UT_BASE : public JoinPlugin::IProvider {
 private:
  int mOrder;

 protected:
  Property mProp;
  NSCam::IMetadata mSavedConfigAppMeta;
  int getTestCaseNum();
  bool isRun(const char *utName, int &order);
  int getPluginOrder();
  void fillRect(IImageBuffer* buffer,
                float fx, float fy, float fw, float fh, char mask);
  void copyImg(const IImageBuffer* in, IImageBuffer* out);
  void drawString(int x, int y, std::string text, IImageBuffer* out);
  float getAppZoomRatio(RequestPtr pRequest);
  void genWarpMap(const IImageBuffer* warp, const JoinImageInfo& warpInfo);
  void genMarginOffSize(MSize warpInSize, int margin, MSize& warpOutSize);
  void genLoseLessCrop(RequestPtr pRequest, const MSize scaledSize,
                       const MSize warpedSize, MRectF& targetCrop,
                       MRectF& scaleRoi);
  IImageBuffer* checkInBuffer(const BufferHandle::Ptr handle,
                              const JoinImageInfo& info,
                              const JoinImageID imageID,
                              std::map<int, JoinImageID>& sIDMap,
                              MSize& inSize);

 public:
  explicit TPI_UT_BASE(const char *utName);
  const Property& property();
  void init();
  void sessionConfig(const SessionParam& param);
  void abort(std::vector<RequestPtr>& pRequests);
  void uninit();
};

#endif  // THIRDPARTY_MTK_S_TPI_UT_S_TPI_UT_H_
