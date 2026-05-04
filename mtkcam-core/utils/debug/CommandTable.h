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

#ifndef UTILS_DEBUG_COMMANDTABLE_H_
#define UTILS_DEBUG_COMMANDTABLE_H_

#include <map>
#include <string>

static auto& getDebuggableMap() {
  static const std::map<std::string, std::string>
  sInst = {
    /**********************************************************************
     *  utils/
     **********************************************************************/
    {   // debug
      "debug",
      "--module debug [--backtrace] \n\t\t"
      "--backtrace: dump the currnet backtrace of this process.\n"
    },
    {   // imgbuf: image buffer heap
      "mcam::IImageBufferHeapManager",
      "--module mcam::IImageBufferHeapManager [options] \n"
      "\t\tPrint debug information of image buffer heap.\n"
    },
    {   // imgbuf: ion devices
      "NSCam::IIonDeviceProvider",
      "--module NSCam::IIonDeviceProvider [options] \n"
      "\t\tPrint debug information of ion devices.\n"
    },
    {   // imgbuf: ion image buffer heap allocator
      "NSCam::IIonImageBufferHeapAllocator",
      "--module NSCam::IIonImageBufferHeapAllocator [options] \n"
      "\t\tPrint debug information of ion image buffer heap allocator.\n"
    },
    {   // IGenericContainerManager
      "NSCam::IGenericContainerManager",
      "--module NSCam::IGenericContainerManager [options] \n"
      "\t\tPrint debug information of IGenericContainerManager.\n"
    },
    {   // ulog: unified log flush
      "NSCam::ULog",
      "--module NSCam::ULog [options] \n"
      "\t\tFlush the buffer in ULog.\n"
    },

    /**********************************************************************
     *  main/
     **********************************************************************/
    {   // HAL3 HIDL: camera device
      "android.hardware.camera.device@3.6::ICameraDevice",
      "--module android.hardware.camera.device@3.6::ICameraDevice \n"
      "\t\tPrint debug information of camera device HAL3 HIDL.\n"
    },
    {   // HAL3 AIDL: camera device
      "android.hardware.camera.device.ICameraDevice",
      "--module android.hardware.camera.device.ICameraDevice \n"
      "\t\tPrint debug information of camera device HAL3 AIDL.\n"
    },
    {   // HAL3: app stream manager
      "NSCam::v3::IAppStreamManager",
      "--module NSCam::v3::IAppStreamManager [options] \n"
      "\t\tPrint debug information of IAppStreamManager.\n"
    },
    {   // HAL3: callback core
      "NSCam::v3::ICallbackCore",
      "--module NSCam::v3::ICallbackCore [options] \n"
      "\t\tPrint debug information of ICallbackCore.\n"
    },

    /**********************************************************************
     *  pipeline
     **********************************************************************/
    {   // IPipelineModelManager
      "NSCam::v3::pipeline::model::IPipelineModelSession",
      "--module NSCam::v3::pipeline::model::IPipelineModelSession\n"
      "\t\tPrint debug information of IPipelineModelSession.\n"
    },

    {   // PipelineBridge
      "NSCam::v3::pipeline::PipelineBridge",
      "--module NSCam::v3::pipeline::PipelineBridge\n"
    },

    {   // IPipelineContextManager
      "NSCam::v3::IPipelineContextManager",
      "--module NSCam::v3::IPipelineContextManager\n"
      "\t\tPrint debug information of IPipelineContextManager.\n"
    },

    {   // IStreamInfoPluginManager
      "NSCam::v3::IStreamInfoPluginManager",
      "--module NSCam::v3::IStreamInfoPluginManager [options] \n"
      "\t\tPrint debug information of IStreamInfoPluginManager.\n"
    },

    {   // IFrameBufferManager
      "NSCam::v3::IFrameBufferManager",
      "--module NSCam::v3::IFrameBufferManager\n"
      "\t\tPrint debug information of IFrameBufferManager.\n"
    },

    {   // IZslProcessor
      "NSCam::v3::IZslProcessor",
      "--module NSCam::v3::IZslProcessor [options]\n"
      "\t\tPrint debug information of IZslProcessor.\n"
    },

    {   // CaptureFeaturePipe
      "NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureFeaturePipe",
      "--module NSCam::NSCamFeature::NSFeaturePipe::NSCapture::"
      "CaptureFeaturePipe\n"
      "\t\tPrint debug information of CaptureFeaturePipe.\n"
    },

    {   // FeaturePipeDebugee
      "NSCam::NSCamFeature::NSFeaturePipe::FeaturePipeDebugee",
      "--module NSCam::NSCamFeature::NSFeaturePipe::FeaturePipeDebugee\n"
      "\t\tPrint debug information of FeaturePipeDebugee "
      "(FeaturePipe Node Status).\n"
    },

    /**********************************************************************
     *  aaa
     **********************************************************************/

    /**********************************************************************
     *  drv
     **********************************************************************/
    {   // ImgStreamMgr
      "NSCam::NSImgStream::ImgStreamMgr",
      "--module NSCam::NSImgStream::ImgStreamMgr\n"
      "\t\tPrint debug information of ImgStreamMgr.\n"
    },
  };
  //
  return sInst;
}
#endif  // UTILS_DEBUG_COMMANDTABLE_H_

