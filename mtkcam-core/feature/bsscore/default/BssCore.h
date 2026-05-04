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
#ifndef FEATURE_BSSCORE_DEFAULT_BSSCORE_H_
#define FEATURE_BSSCORE_DEFAULT_BSSCORE_H_

#include <MTKBss.h>
#include <mtkcam-interfaces/feature/bsscore/IBssCore.h>
#include <mtkcam-interfaces/utils/hw/IFDContainer.h>

#include <map>
#include <memory>
#include <vector>

namespace BSScore {

static const int MFC_GMV_CONFX_TH = 25;
static const int MFC_GMV_CONFY_TH = 25;
static const int MAX_GMV_CNT = MAX_FRAME_NUM;

struct GMV {
  MINT32 x = 0;
  MINT32 y = 0;
};

class BssCore : public IBssCore {
 public:
  BssCore();
  ~BssCore();
  MVOID Init(MINT32 SensorIndex);
  MBOOL doBss(std::vector<RequestPtr>& rvReadyRequests,
              std::vector<MUINT32>& BSSOrder,
              int& frameNumToSkip);
  const std::map<MINT32, MINT32>& getExifDataMap();

  MUINT32 getZipOutSize(mcam::IImageBuffer* input, NSCam::IMetadata* pHalMeta);
  MVOID doZip(mcam::IImageBuffer* input,
              mcam::IImageBuffer* output,
              MUINT32 ImgOutSize,
              NSCam::IMetadata* pHalMeta,
              MBOOL isFirst);

 private:
  mutable std::mutex mNvramChunkLock;
  MINT32 mSensorIndex;
  MINT32 mDebugLevel;
  MINT32 mMfnrQueryIndex;
  MINT32 mMfnrDecisionIso;
  MINT32 mDebugDump;
  MINT32 mEnableBSSOrdering;
  MINT32 mDebugDrop;
  MINT32 mDebugLoadIn;
  std::map<MINT32, MINT32> mExifData;
};  // class BssCore

}  // namespace BSScore

#endif  // FEATURE_BSSCORE_DEFAULT_BSSCORE_H_
