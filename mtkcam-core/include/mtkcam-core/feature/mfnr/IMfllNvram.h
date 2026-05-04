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
#ifndef INCLUDE_MTKCAM_CORE_FEATURE_MFNR_IMFLLNVRAM_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_MFNR_IMFLLNVRAM_H_

#include "MfllDefs.h"
#include "MfllTypes.h"

#include <memory>

/**
 *  MfllNvram has responsibility to read NVRAM data chunk. Different platform
 *  may have different structures to format the chunk. Here only provide a way
 *  to read the NVRAM data chunk, without format it to the certain structures.
 *
 *  MfllNVram uses cache mechanism, which means it's cheap to create the several
 *  instances, all of them shared w/ the same memory chunk (if sensor ID
 * equals).
 */
namespace mfll {
class IMfllNvram {
 public:
  struct ConfigParams {
    // [in]
    int iSensorId;
    bool bFlashOn;
    // [out]
    int iQueryIndex_Bss;
    int iQueryIndex_Mfnr;
    int iQueryIndex_MfnrTh;
    ConfigParams()
        : iSensorId(0),
          bFlashOn(false),
          iQueryIndex_Bss(-1),
          iQueryIndex_Mfnr(-1),
          iQueryIndex_MfnrTh(-1) {}
    explicit ConfigParams(int sensorId)
        : iSensorId(sensorId),
          bFlashOn(false),
          iQueryIndex_Bss(-1),
          iQueryIndex_Mfnr(-1),
          iQueryIndex_MfnrTh(-1) {}
  };

 public:
  static std::shared_ptr<IMfllNvram> createInstance(void);

  /* interfaces */
 public:
  /* NVRAM data chunk is takes sensor ID to be found.
   *  @param sensorId             There're different NVRAM settings in the
   *                              different sensors.
   */
  virtual enum MfllErr init(int sensorId) = 0;

  /* New NVRAM data chunk is takes sensor ID and more params to be found.
   *  @param params               There're different NVRAM settings in the
   *                              different params.
   */
  virtual enum MfllErr init(IMfllNvram::ConfigParams& params) = 0;

  /* Returns a copied data chunk.
   *  @param [out] bufferSize     Represents buffer size. This argument can be
   *                              null.
   *  @return                     Address of the buffer, if read fail returns
   *                              null.
   */
  virtual std::shared_ptr<char> chunk(size_t* bufferSize = nullptr) = 0;

  /* Returns a copied data chunk of MFNR, new after ISP6.0, it should same as
   * getChunk.
   *  @param [out] bufferSize     Represents buffer size. This argument can be
   *                              null.
   *  @return                     Address of the buffer, if read fail returns
   *                              null.
   */
  virtual std::shared_ptr<char> chunkMfnr(size_t* bufferSize = nullptr) = 0;

  /* Returns a copied data chunk of MFNR_TH, new after ISP6.0
   *  @param [out] bufferSize     Represents buffer size. This argument can be
   *                              null.
   *  @return                     Address of the buffer, if read fail returns
   *                              null.
   */
  virtual std::shared_ptr<char> chunkMfnrTh(size_t* bufferSize = nullptr) = 0;

  /* Returns data chunk address.
   *  @param [out] bufferSize     Represents buffer size. This argument can be
   *                              null.
   *  @return                     Address of the buffer, if read fail returns
   *                              null.
   */
  virtual const char* getChunk(size_t* bufferSize = nullptr) = 0;

  /* Returns data chunk address of MFNR, new after ISP6.0, it should same as
   * getChunk.
   *  @param [out] bufferSize     Represents buffer size. This argument can be
   *                              null.
   *  @return                     Address of the buffer, if read fail returns
   *                              null.
   */
  virtual const char* getChunkMfnr(size_t* bufferSize = nullptr) = 0;

  /* Returns data chunk address of MFNR_TH, new after ISP6.0
   *  @param [out] bufferSize     Represents buffer size. This argument can be
   *                              null.
   *  @return                     Address of the buffer, if read fail returns
   *                              null.
   */
  virtual const char* getChunkMfnrTh(size_t* bufferSize = nullptr) = 0;

  virtual ~IMfllNvram() {}
};
}; /* namespace mfll */

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_MFNR_IMFLLNVRAM_H_
