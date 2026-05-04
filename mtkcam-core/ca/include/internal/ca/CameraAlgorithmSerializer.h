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
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#ifndef CA_INCLUDE_INTERNAL_CA_CAMERAALGORITHMSERIALIZER_H_
#define CA_INCLUDE_INTERNAL_CA_CAMERAALGORITHMSERIALIZER_H_

#include <mtkcam-core/ca/ICameraAlgorithm.h>
#include <mtkcam-core/ipc/Message.h>

#include <vector>

namespace NSCam {
namespace ca {

class CameraAlgorithmSerializer {
 public:
  // write raw buffers in len bytes into dest message.
  // @param src source buffer pointer
  // @param len the size in byte of the source buffer
  // @param dest destination message
  static int32_t write(const void* src,
                       std::size_t len,
                       ::NSCam::ipc::Message& dest);

  // Memory_Layout = Buffer_Count(std::size_t) | { Buffer_Layout }+
  // Buffer_Layout = idSize | Plane_Count(std::size_t) | { Plane_Layout }+
  // Plane_Layout  = planeSize
  // Open file descriptors are placed in Message::Payload::fds.
  // @param src a source list of CameraAlgorithmBuffer
  // @param dest destination message
  static int32_t write(const std::vector<CameraAlgorithmBuffer>& src,
                       ::NSCam::ipc::Message& dest);
  static int32_t write(const CameraAlgorithmRequest& src,
                       ::NSCam::ipc::Message& dest);

  // read raw buffers from src message and write into dest buffers in len bytes.
  // @param src source message
  // @param dest destination buffer pointer
  // @param len the size in byte of the destination buffer
  static int32_t read(const ::NSCam::ipc::Message& src,
                      void*& dest,
                      std::size_t len);

  // Memory_Layout = Buffer_Count(std::size_t) | { Buffer_Layout }+
  // Buffer_Layout = idSize | Plane_Count(std::size_t) | { Plane_Layout }+
  // Plane_Layout  = planeSize
  // Open file descriptors are placed in Message::Payload::fds.
  // @param src source message
  // @param dest a destination list of CameraAlgorithmBuffer
  static int32_t read(const ::NSCam::ipc::Message& src,
                      std::vector<CameraAlgorithmBuffer>& dest);
  static int32_t read(const ::NSCam::ipc::Message& src,
                      CameraAlgorithmRequest& dest);
};  // class CameraAlgorithmSerializer

}  // namespace ca
}  // namespace NSCam

#endif  // CA_INCLUDE_INTERNAL_CA_CAMERAALGORITHMSERIALIZER_H_
