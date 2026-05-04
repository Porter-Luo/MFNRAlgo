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

#ifndef FEATURE_BSSCORE_2_0_INCLUDE_IBSSINPUTHELPER_H_
#define FEATURE_BSSCORE_2_0_INCLUDE_IBSSINPUTHELPER_H_

#include <libBSSwrapper.h>
#include <mtkcam-core/feature/featurePipe/CaptureTuningProvider.h>
#include <mtkcam-core/feature/featurePipe/CapturePerfCtrler.h>
#include <mtkcam-interfaces/feature/bsscore/IBssCore.h>
#include <mtkcam-interfaces/utils/ScenarioRecorder/IScenarioRecorder.h>
#include <mtkcam-interfaces/utils/ScenarioRecorder/ScenarioRecorderDef.h>
#include <mtkcam-interfaces/utils/hw/IBssContainer.h>
#include <mtkcam-interfaces/utils/hw/IFDContainer.h>
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>

#include <map>
#include <memory>
#include <vector>

#include "BasicModule/auto/isp/isp_db_Type.h"


// Transfer FD to BSS_FD
struct MTKBSSFDInfo {
  IBssFaceMetadata facedata;
  IBssFace faces[15];
  IBssFaceInfo posInfo[15];
  MTKBSSFDInfo() : facedata{}, faces{}, posInfo{} {};
  ~MTKBSSFDInfo() {}

  void parser(FD_DATATYPE& mtkFace) {
#define MFLLBSS_COPY(param1, param2, element) \
  do {                                        \
    param1.element = param2.element;          \
  } while (0)
#define MFLLBSS_COPY_ARRAY(param1, param2, array, size) \
  do {                                                  \
    for (int i = 0; i < size; i++)                      \
      param1.array[i] = param2.array[i];                \
  } while (0)
#define MFLLBSS_COPY_ARRAY2(param1, param2, array, M, N) \
  do {                                                   \
    for (int j = 0; j < N; j++)                          \
      for (int i = 0; i < M; i++)                        \
        param1.array[i][j] = param2.array[i][j];         \
  } while (0)

#define MFLLBSS_FACEMETA_COPY(element) \
  MFLLBSS_COPY(facedata, mtkFace.facedata, element)
#define MFLLBSS_FACEMETA_COPY_ARRAY(array, size) \
  MFLLBSS_COPY_ARRAY(facedata, mtkFace.facedata, array, size)
#define MFLLBSS_FACEMETA_COPY_ARRAY2(array, M, N) \
  MFLLBSS_COPY_ARRAY2(facedata, mtkFace.facedata, array, M, N)
    // BssFaceMetadata facedata
    MFLLBSS_FACEMETA_COPY(number_of_faces);
    //
    facedata.faces = &faces[0];
    facedata.posInfo = &posInfo[0];
    MFLLBSS_FACEMETA_COPY_ARRAY(faces_type, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY2(motion, 15, 2);
    //
    MFLLBSS_FACEMETA_COPY(ImgWidth);
    MFLLBSS_FACEMETA_COPY(ImgHeight);
    //
    MFLLBSS_FACEMETA_COPY(gmIndex);
    MFLLBSS_FACEMETA_COPY(gmData);
    MFLLBSS_FACEMETA_COPY(gmSize);
    MFLLBSS_FACEMETA_COPY(genderNum);
    MFLLBSS_FACEMETA_COPY(poseNum);
    MFLLBSS_FACEMETA_COPY(landmarkNum);
    MFLLBSS_FACEMETA_COPY_ARRAY(leyex0, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(leyey0, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(leyex1, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(leyey1, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(reyex0, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(reyey0, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(reyex1, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(reyey1, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(nosex, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(nosey, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(mouthx0, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(mouthy0, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(mouthx1, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(mouthy1, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(leyeux, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(leyeuy, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(leyedx, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(leyedy, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(reyeux, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(reyeuy, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(reyedx, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(reyedy, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(fa_cv, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(fld_rip, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(fld_rop, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY2(YUVsts, 15, 5);
    MFLLBSS_FACEMETA_COPY_ARRAY(fld_GenderLabel, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(fld_GenderInfo, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(GenderLabel, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(oGenderLabel, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(GenderCV, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY(RaceLabel, 15);
    MFLLBSS_FACEMETA_COPY_ARRAY2(RaceCV, 15, 4);
    //
    MFLLBSS_FACEMETA_COPY_ARRAY2(poseinfo, 15, 10);
    //
    MFLLBSS_FACEMETA_COPY(timestamp);
    //
    MFLLBSS_COPY(facedata.CNNFaces, mtkFace.facedata.CNNFaces, PortEnable);
    MFLLBSS_COPY(facedata.CNNFaces, mtkFace.facedata.CNNFaces, IsTrueFace);
    MFLLBSS_COPY(facedata.CNNFaces, mtkFace.facedata.CNNFaces, CnnResult0);
    MFLLBSS_COPY(facedata.CNNFaces, mtkFace.facedata.CNNFaces, CnnResult1);

    // FD_DATATYPE.faces[15] is with smooth
    // FD_DATATYPE.faces_origin[15] is without smooth
    for (size_t f = 0; f < 15; f++) {
      MFLLBSS_COPY_ARRAY(faces[f], mtkFace.facedata.faces_origin[f], rect, 4);
      MFLLBSS_COPY(faces[f], mtkFace.facedata.faces_origin[f], score);
      MFLLBSS_COPY(faces[f], mtkFace.facedata.faces_origin[f], id);
      MFLLBSS_COPY_ARRAY(faces[f],
                          mtkFace.facedata.faces_origin[f], left_eye, 2);
      MFLLBSS_COPY_ARRAY(faces[f],
                          mtkFace.facedata.faces_origin[f], right_eye, 2);
      MFLLBSS_COPY_ARRAY(faces[f], mtkFace.facedata.faces_origin[f], mouth, 2);
    }
    // BssFaceInfo     posInfo[15];
    for (size_t p = 0; p < 15; p++) {
      MFLLBSS_COPY(posInfo[p], mtkFace.facedata.posInfo[p], rop_dir);
      MFLLBSS_COPY(posInfo[p], mtkFace.facedata.posInfo[p], rip_dir);
    }

#undef MFLLBSS_FACEMETA_COPY_ARRAY2
#undef MFLLBSS_FACEMETA_COPY_ARRAY
#undef MFLLBSS_FACEMETA_COPY
#undef MFLLBSS_COPY_ARRAY2
#undef MFLLBSS_COPY_ARRAY
#undef MFLLBSS_COPY
  }
};

namespace BSScore {

class IBssInputHelper {
 public:
  /* interfaces */
  static std::shared_ptr<IBssInputHelper> createInstance(MINT32 SensorIndex);

  virtual MVOID prepareInputDataForExecute(
                                    const std::vector<RequestPtr>& rvRequests,
                                    IBSS_INPUT_DATA_G& bss_input,
                                    vector<MTKBSSFDInfo>& bss_fddata,
                                    BSS_DATATYPE* pBssData) = 0;

  virtual MVOID reloadFdDataForRestore(
                              const std::vector<RequestPtr> &doBssRequests,
                              IBSS_INPUT_DATA_G &bssInData,
                              const BSS_DATATYPE* bssData) = 0;

 protected:
  virtual ~IBssInputHelper() = default;
};  // class IBssInputHelper

}  // namespace BSScore

#endif  // FEATURE_BSSCORE_2_0_INCLUDE_IBSSINPUTHELPER_H_
