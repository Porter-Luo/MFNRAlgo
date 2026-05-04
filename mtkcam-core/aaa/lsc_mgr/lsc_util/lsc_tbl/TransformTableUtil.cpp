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
#define LOG_TAG "LscTransformTableUtil"

#include <LscUtil.h>
#include <ShadingTblTransform.h>
#include <aaa/lsc_mgr/lsc_util/lsc_tbl/TransformTableUtil.h>

#include <memory>
#include <string>
#include <vector>

static std::mutex g_algo_mutex;

void multiplyGainTo1x(const PACK_GAIN_INPUT_T& input,
                      std::vector<unsigned int>& packedGain) {
  const int mtk_gain_1x = 8192;
  const int base = mtk_gain_1x / input.third_party_gain_1x;
  const int gridSize = input.in_grid_x * input.in_grid_y;
  const unsigned int channelNum = 4;
  const unsigned int tableSize = gridSize * channelNum;
  packedGain.resize(tableSize);
  for (int index = 0; index < tableSize; index++) {
    packedGain[index] = input.unpackedGainTable[index] * base;
  }
}

void packGain(const PACK_GAIN_INPUT_T& input,
              std::vector<unsigned int>& packedGain) {
  const int mtk_gain_1x = 8192;
  const int base = mtk_gain_1x / input.third_party_gain_1x;
  const int gridSize = input.in_grid_x * input.in_grid_y;
  packedGain.resize(gridSize * 2);
  unsigned int cnt = 0;
  const int B_index = gridSize * 0;
  const int Gb_index = gridSize * 1;
  const int Gr_index = gridSize * 2;
  const int R_index = gridSize * 3;
  for (int y = 0; y < input.in_grid_y; y++) {
    std::string resultLine = "";
    for (int x = 0; x < input.in_grid_x; x++) {
      const unsigned int offset = y * input.in_grid_x + x;
      const unsigned int b_gain =
          input.unpackedGainTable[B_index + offset] * base;
      const unsigned int gb_gain =
          input.unpackedGainTable[Gb_index + offset] * base;
      const unsigned int gr_gain =
          input.unpackedGainTable[Gr_index + offset] * base;
      const unsigned int r_gain =
          input.unpackedGainTable[R_index + offset] * base;
      packedGain[cnt] = gb_gain << 16 | b_gain;
      resultLine += std::to_string(packedGain[cnt]) + " ";
      cnt++;
      packedGain[cnt] = r_gain << 16 | gr_gain;
      resultLine += std::to_string(packedGain[cnt]) + " ";
      cnt++;
    }
    LSC_LOG_IF(input.log_en, "packed result #%02d: %s", y, resultLine.c_str());
  }
}

void transGainToCoef(const UNPACKED_GAIN_TO_COEF_INPUT_T& input,
                     TRANSFORM_WORKING_BUFFER_AND_TABLE_T& inout) {
  std::vector<unsigned int> multiplied1xGain;
  PACK_GAIN_INPUT_T multiplyGainInput = {
      .unpackedGainTable = input.unpackedGainTable,
      .in_grid_x = input.in_grid_x,
      .in_grid_y = input.in_grid_y,
      .third_party_gain_1x = input.third_party_gain_1x,
      .log_en = input.log_en,
  };
  multiplyGainTo1x(multiplyGainInput, multiplied1xGain);

  LSC_WORKBUF_SIZE aGetBufSize = {};
  ShadingTrans shadingTrans;
  shadingTrans.shading_get_workbuf_size(&aGetBufSize);
  if (false == inout.workingBufferIsInit) {
    inout.workingBuffer =
        std::make_unique<int[]>(aGetBufSize.out_trans_work_buf_size);
    inout.workingBufferIsInit = true;
  }

  SHADING_TRFM_CONF trfm = {};

  const unsigned int hw_coef_size =
      (DEFAULT_GRID_X_SIZE - 1) * (DEFAULT_GRID_Y_SIZE - 1) * 4 * 4 * 8;
  if (hw_coef_size != inout.outputCoefTable.size()) {
    inout.outputCoefTable.resize(hw_coef_size);
  }

  //======================== Setting Input/Output Para =====================//
  trfm.working_buff_addr = reinterpret_cast<void*>(inout.workingBuffer.get());
  trfm.working_buff_size = aGetBufSize.out_trans_work_buf_size;

  trfm.input.data_type = SHADING_TYPE_GAIN;
  trfm.input.img_width = input.raw_wd;
  trfm.input.img_height = input.raw_ht;
  trfm.input.grid_x = input.in_grid_x;
  trfm.input.grid_y = input.in_grid_y;
  trfm.input.table = (unsigned int*)multiplied1xGain.data();

  trfm.output.data_type = SHADING_TYPE_COEFF;
  trfm.output.img_width = input.raw_wd;
  trfm.output.img_height = input.raw_ht;
  trfm.output.grid_x = DEFAULT_GRID_X_SIZE;
  trfm.output.grid_y = DEFAULT_GRID_Y_SIZE;
  trfm.output.table = (unsigned int*)inout.outputCoefTable.data();
  g_algo_mutex.lock();
  LSC_RESULT transformResult = shadingTrans.shading_transform_unpacked(trfm);
  g_algo_mutex.unlock();
  return;
}

/*******************************************************************************
 * NSIspTuning::ILscTable::ConfigBlk
 * NSIspTuning::ILscTable::Config
 *******************************************************************************/
NSIspTuning::ILscTable::Config makeConfig(int32_t _i4ImgWd,
                                          int32_t _i4ImgHt,
                                          int32_t _i4GridX,
                                          int32_t _i4GridY) {
  NSIspTuning::ILscTable::Config config;
  config.i4ImgWd = _i4ImgWd;
  config.i4ImgHt = _i4ImgHt;
  config.i4GridX = _i4GridX;
  config.i4GridY = _i4GridY;

  if (config.i4GridX > 200 || config.i4GridX <= 2 || config.i4GridY > 200 ||
      config.i4GridY <= 2) {
    // assert
    LSC_ASSERT(false, "Abnormal grid X(%d) Y(%d)", config.i4GridX,
               config.i4GridY);
    config.i4GridX = 17;
    config.i4GridY = 17;
  }
  config.rCfgBlk = NSIspTuning::ILscTable::ConfigBlk(
      config.i4ImgWd, config.i4ImgHt, config.i4GridX, config.i4GridY);
  return config;
}

NSIspTuning::ILscTable::Config makeConfig(
    const NSIspTuning::ILscTable::ConfigBlk& _rCfgBlk) {
  NSIspTuning::ILscTable::Config config;
  config.i4ImgWd = (_rCfgBlk.i4BlkW * (_rCfgBlk.i4BlkX - 2) +
                    _rCfgBlk.i4BlkFirstW + _rCfgBlk.i4BlkLastW) *
                   2;
  config.i4ImgHt = (_rCfgBlk.i4BlkH * (_rCfgBlk.i4BlkY - 2) +
                    _rCfgBlk.i4BlkFirstH + _rCfgBlk.i4BlkLastH) *
                   2;
  config.i4GridX = _rCfgBlk.i4BlkX + 1;
  config.i4GridY = _rCfgBlk.i4BlkY + 1;

  if (config.i4GridX > 200 || config.i4GridX <= 2 || config.i4GridY > 200 ||
      config.i4GridY <= 2) {
    LSC_ASSERT(false, "Abnormal grid X(%d) Y(%d)", config.i4GridX,
               config.i4GridY);
    config.i4GridX = 17;
    config.i4GridY = 17;
  }
  config.rCfgBlk = NSIspTuning::ILscTable::ConfigBlk(
      config.i4ImgWd, config.i4ImgHt, config.i4GridX, config.i4GridY);
  return config;
}
