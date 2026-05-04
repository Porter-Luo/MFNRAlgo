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
 * MediaTek Inc. (C) 2016. All rights reserved.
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
#ifndef FEATURE_MFNR_CORE_INC_MFLLFEATUREDUMP_H_
#define FEATURE_MFNR_CORE_INC_MFLLFEATUREDUMP_H_

#include <mtkcam-core/feature/mfnr/IMfllCore.h>
#include <mtkcam-core/feature/mfnr/IMfllEventListener.h>
#include <mtkcam-core/feature/featurePipe/CaptureNddProvider.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include <mtkcam-interfaces/thirdparty/mtk/mtk_feature_type.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <tuning_mapping/cam_idx_struct_ext.h>

#include <string>
#include <vector>

#define MFLL_DUMP_DEFAUL_PATH "/data/vendor/camera_dump/"

#define MFLL_DUMP_PATTERN_UNIQUEKEY "{UNIQUEKEY}"
#define MFLL_DUMP_PATTERN_FRAMENUM "{FRAMENO}"
#define MFLL_DUMP_PATTERN_REQUESTNUM "{REQUESTNO}"
#define MFLL_DUMP_PATTERN_ISO "{ISO}"
#define MFLL_DUMP_PATTERN_EXP "{EXP}"
#define MFLL_DUMP_PATTERN_STAGE "{STAGE}"
#define MFLL_DUMP_PATTERN_BUFFERNAME "{BUFNAME}"
#define MFLL_DUMP_PATTERN_WIDTH "{WIDTH}"
#define MFLL_DUMP_PATTERN_HEIGHT "{HEIGHT}"
#define MFLL_DUMP_PATTERN_ALIGNWIDTH "{ALIGNWIDTH}"
#define MFLL_DUMP_PATTERN_ALIGNHEIGHT "{ALIGNHEIGHT}"
#define MFLL_DUMP_PATTERN_STRIDE "{STRIDE}"
#define MFLL_DUMP_PATTERN_BAYERORDER "{BAYERORDER}"
#define MFLL_DUMP_PATTERN_BITS "{BITS}"
#define MFLL_DUMP_PATTERN_EXTENSION "{EXT}"

#define MFLL_DUMP_FILE_NAME_RAW                                         \
  "{UNIQUEKEY}-{REQUESTNO}-{FRAMENO}-mfll-iso-{ISO}-exp-{EXP}-{STAGE}-" \
  "{BUFNAME}__{WIDTH}x{HEIGHT}_{BITS}_{BAYERORDER}.{EXT}"

#define MFLL_DUMP_FILE_NAME_OTHER                                       \
  "{UNIQUEKEY}-{REQUESTNO}-{FRAMENO}-mfll-iso-{ISO}-exp-{EXP}-{STAGE}-" \
  "{BUFNAME}__{WIDTH}x{HEIGHT}.{EXT}"

#define MFLL_DUMP_FILE_NAME_RAW_ALIGNMENT                                  \
  "{UNIQUEKEY}-{REQUESTNO}-{FRAMENO}-mflldump-iso-{ISO}-exp-{EXP}-{STAGE}-"    \
  "{BUFNAME}-PW{ALIGNWIDTH}-PH{ALIGNHEIGHT}-BW{STRIDE}__{WIDTH}x{HEIGHT}_" \
  "{BITS}_{BAYERORDER}.{EXT}"

#define MFLL_DUMP_FILE_NAME_OTHER_ALIGNMENT                                \
  "{UNIQUEKEY}-{REQUESTNO}-{FRAMENO}-mflldump-iso-{ISO}-exp-{EXP}-{STAGE}-"    \
  "{BUFNAME}-PW{ALIGNWIDTH}-PH{ALIGNHEIGHT}-BW{STRIDE}__{WIDTH}x{HEIGHT}." \
  "{EXT}"

namespace mfll {

/**
 *  Dump Mechanism
 *
 *  This plug-in provides a mechanism to dump frame data for every stage.
 */
class MfllFeatureDump : public IMfllEventListener {
 public:
  typedef struct _DumpFlag {
    int raw;
    int yuv;
    int mfb;
    int mix;
    int jpeg;
    int postview;
    int exif;
  } DumpFlag;

  typedef enum tagDumpStage {
    DumpStage_Capture = 0,
    DumpStage_Bss,
    DumpStage_Base,
    DumpStage_Golden,
    DumpStage_Memc,
    DumpStage_Mfb,
    DumpStage_Mix,
    DumpStage_Rwb,
    DumpStage_Jpeg,
    DumpStage_Postview,
    /* size */
    DumpStage_Size
  } DumpStage;

 public:
  MfllFeatureDump(void);

  virtual ~MfllFeatureDump(void);

  /* implementation */
 public:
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
  virtual vector<enum EventType> getListenedEventTypes(void);

  /* interface */
 public:
  inline void setFilePath(const std::string& s) { m_filepath = s; }
  inline void setDumpFlag(const DumpFlag& flags) { m_dumpFlag = flags; }
  std::string getFilePath(void) { return m_filepath; }

 private:
  DumpFlag m_dumpFlag;
  std::string m_filepath;

  void dump_image(IMfllImageBuffer* pImg,
                  const DumpStage& stage,
                  const char* name,
                  int number = 0);
  void dumpCapture(IMfllCore* pCore);
  void dumpBaseStage(IMfllCore* pCore);
  void dumpMfbStage(IMfllCore* pCore, int index);
  void dumpDsStage(IMfllCore* pCore, int index);
  void dumpMsfStage(IMfllCore* pCore, int index);
  void dumpMixStage(IMfllCore* pCore);
  NSIspTuning::EStage_T getBlendStage(IMfllCore* pCore, int stage, int index);
};      /* class MfllFeatureDump */
};      /* namespace mfll */
#endif  // FEATURE_MFNR_CORE_INC_MFLLFEATUREDUMP_H_
