/********************************************************************************************
 *     Copyright [2020] <MediaTek>
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
 "AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
 IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
 FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
 ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
 USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
 TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
 SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 PRINCIPLES.
 ************************************************************************************************/
#ifndef AAA_LSC_MGR_LSC_UTIL_LSC_TBL_TRANSFORMTABLEUTIL_H_
#define AAA_LSC_MGR_LSC_UTIL_LSC_TBL_TRANSFORMTABLEUTIL_H_

#include <aaa_types.h>
#include <lsc/ILscTable.h>
#include <mtkcam-interfaces/def/common.h>
#include <public/aaa_hal_common.h>

#include <vector>

#include <memory>

#define DEFAULT_GRID_X_SIZE (17)
#define DEFAULT_GRID_Y_SIZE (17)
#define MAX_GAIN_TABLE_SIZE (17 * 17 * 4)  // 1156

typedef struct {
  const std::vector<unsigned int>& unpackedGainTable;
  unsigned int in_grid_x;
  unsigned int in_grid_y;
  unsigned int third_party_gain_1x;
  bool log_en;
} PACK_GAIN_INPUT_T;

typedef struct {
  const std::vector<unsigned int>& unpackedGainTable;
  unsigned int raw_wd;
  unsigned int raw_ht;
  unsigned int in_grid_x;
  unsigned int in_grid_y;
  unsigned int third_party_gain_1x;
  bool log_en;
} UNPACKED_GAIN_TO_COEF_INPUT_T;

typedef struct {
  bool& workingBufferIsInit;
  std::unique_ptr<int[]>& workingBuffer;
  std::vector<uint8_t>& outputCoefTable;
} TRANSFORM_WORKING_BUFFER_AND_TABLE_T;

void multiplyGainTo1x(const PACK_GAIN_INPUT_T& input,
                      std::vector<unsigned int>& packedGain);

void packGain(const PACK_GAIN_INPUT_T& input,
              std::vector<unsigned int>& packedGain);
void transGainToCoef(const UNPACKED_GAIN_TO_COEF_INPUT_T& input,
                     TRANSFORM_WORKING_BUFFER_AND_TABLE_T& inout);
NSIspTuning::ILscTable::Config makeConfig(int32_t _i4ImgWd,
                                          int32_t _i4ImgHt,
                                          int32_t _i4GridX,
                                          int32_t _i4GridY);

NSIspTuning::ILscTable::Config makeConfig(
    const NSIspTuning::ILscTable::ConfigBlk& _rCfgBlk);

#endif  // AAA_LSC_MGR_LSC_UTIL_LSC_TBL_TRANSFORMTABLEUTIL_H_
