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
 * MediaTek Inc. (C) 2015. All rights reserved.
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
#define LOG_TAG "MfllCore/Mfb"

#include <mtkcam-core/feature/mfnr/IMfllMfb.h>
#include <mtkcam-core/feature/mfnr/MfllLog.h>

#include <deque>   // std::deque
#include <memory>  // std::unique_ptr
#include <vector>

namespace mfll {

#define MFLL_DUMP_IMAGE(index, image, dump)                        \
  {                                                                \
    mfllLogD("%s:%d %s = %p", __FUNCTION__, index, #image, image); \
    if (dump && image)                                             \
      image->dumpDebugLog(#image);                                 \
  }

#define MFLL_DUMP_PYRAMID(index, pyramid, dump)                       \
  for (size_t i = 0; i < pyramid.size(); i++) {                       \
    char name[200];                                                   \
    memset(name, 0, sizeof(name));                                    \
    snprintf(name, sizeof(name) - 1, "%s[%d]", #pyramid, i);          \
    mfllLogD("%s:%d %s = %p", __FUNCTION__, index, name, pyramid[i]); \
    if (dump && pyramid[i])                                           \
      pyramid[i]->dumpDebugLog(name);                                 \
  }

class MfllMfb : public IMfllMfb {
 public:
  MfllMfb(void) {}
  ~MfllMfb(void) {}

  /* implementations of IMfllMfb */
 public:
  enum MfllErr init(int sensorId __attribute__((unused))) { return MfllErr_Ok; }

  void setMfllCore(IMfllCore* c __attribute__((unused))) {}

  void setShotMode(const enum MfllMode& mode __attribute__((unused))) {}

  enum MfllErr encodeMe(int index,
                        IMfllImageBuffer* input,
                        IMfllImageBuffer* output,
                        IMfllImageBuffer* tncso) {
    {
      std::lock_guard<decltype(mlogMx)> lk(mlogMx);
      mfllLogD("%s: index = %d", __FUNCTION__, index);
      //
      MFLL_DUMP_IMAGE(index, input, true);
      MFLL_DUMP_IMAGE(index, output, true);
      MFLL_DUMP_IMAGE(index, tncso, true);
    }
    //
    usleep(10 * 1000);
    mfllLogD("%s: Fake driver, sleep only", __FUNCTION__);
    return MfllErr_Ok;
  }

  enum MfllErr encodeDownScaling(int index,
                                 vector<IMfllImageBuffer*>& pyramid,
                                 IMfllImageBuffer* mc,
                                 IMfllImageBuffer* warping,
                                 IMfllImageBuffer* vb1) {
    {
      std::lock_guard<decltype(mlogMx)> lk(mlogMx);
      mfllLogD("%s: index = %d", __FUNCTION__, index);
      //
      MFLL_DUMP_PYRAMID(index, pyramid, true);
      MFLL_DUMP_IMAGE(index, mc, true);
      MFLL_DUMP_IMAGE(index, warping, true);
      MFLL_DUMP_IMAGE(index, vb1, true);
    }
    //
    usleep(50 * 1000);
    mfllLogD("%s: Fake driver, sleep only", __FUNCTION__);
    return MfllErr_Ok;
  }

  enum MfllErr encodeDownScalingValidBit(int index,
                                         vector<IMfllImageBuffer*>& vb) {
    {
      std::lock_guard<decltype(mlogMx)> lk(mlogMx);
      mfllLogD("%s: index = %d", __FUNCTION__, index);
      //
      MFLL_DUMP_PYRAMID(index, vb, true);
    }
    //
    usleep(15 * 1000);
    mfllLogD("%s: Fake driver, sleep only", __FUNCTION__);
    return MfllErr_Ok;
  }

  enum MfllErr encodeMultiScaleBlend(int index,
                                     vector<IMfllImageBuffer*>& base,
                                     vector<IMfllImageBuffer*>& ref,
                                     vector<IMfllImageBuffer*>& out,
                                     vector<IMfllImageBuffer*>& wt_in,
                                     vector<IMfllImageBuffer*>& wt_out,
                                     vector<IMfllImageBuffer*>& vb,
                                     vector<IMfllImageBuffer*>& tnr,
                                     vector<IMfllImageBuffer*>& motion,
                                     IMfllImageBuffer* difference,
                                     IMfllImageBuffer* conf,
                                     IMfllImageBuffer* tncso,
                                     IMfllImageBuffer* thumbnail,
                                     const MfllRect_t& output_crop,
                                     const MfllRect_t& thumbnail_crop) {
    {
      std::lock_guard<decltype(mlogMx)> lk(mlogMx);
      mfllLogD("%s: index = %d", __FUNCTION__, index);
      //
      MFLL_DUMP_PYRAMID(index, base, true);
      MFLL_DUMP_PYRAMID(index, ref, true);
      MFLL_DUMP_PYRAMID(index, out, true);
      MFLL_DUMP_PYRAMID(index, wt_in, true);
      MFLL_DUMP_PYRAMID(index, wt_out, true);
      MFLL_DUMP_PYRAMID(index, vb, true);
      MFLL_DUMP_PYRAMID(index, tnr, true);
      MFLL_DUMP_PYRAMID(index, motion, true);
      MFLL_DUMP_IMAGE(index, difference, true);
      MFLL_DUMP_IMAGE(index, conf, true);
      MFLL_DUMP_IMAGE(index, tncso, true);
      MFLL_DUMP_IMAGE(index, thumbnail, true);
      mfllLogD("%s:%d output_crop = (%d, %d), (%d, %d)", __FUNCTION__,
               index, output_crop.x, output_crop.y, output_crop.w,
               output_crop.h);
      mfllLogD("%s:%d thumbnail_crop = (%d, %d), (%d, %d)", __FUNCTION__,
               index, thumbnail_crop.x, thumbnail_crop.y, thumbnail_crop.w,
               thumbnail_crop.h);
    }
    //
    usleep(50 * 1000);
    mfllLogD("%s: Fake driver, sleep only", __FUNCTION__);
    return MfllErr_Ok;
  }

  enum MfllErr setSyncPrivateData(const std::deque<void*>& dataset
                                  __attribute__((unused))) {
    for (size_t i = 0 ; i < dataset.size() ; i++)
      mfllLogD("%s: dataset[%u] = %p", __FUNCTION__, i, dataset[i]);
    return MfllErr_Ok;
  }

  enum MfllErr setHalMetaOutput(void* pMeta) {
    mfllLogD("%s: pMeta = %p", __FUNCTION__, pMeta);
    return MfllErr_Ok;
  }

  enum MfllErr setAppMetaOutput(void* pMeta) {
    mfllLogD("%s: pMeta = %p", __FUNCTION__, pMeta);
    return MfllErr_Ok;
  }

  enum MfllErr setMixDebug(std::shared_ptr<IMfllImageBuffer> buffer) {
    mfllLogD("%s: buffer = %p", __FUNCTION__, buffer.get());
    return MfllErr_Ok;
  }

 private:
  std::mutex mlogMx;
};

std::shared_ptr<IMfllMfb> IMfllMfb::createInstance(void) {
  return std::shared_ptr<IMfllMfb>(new MfllMfb());
}

}  // namespace mfll
