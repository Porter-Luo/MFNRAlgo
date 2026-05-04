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
#define LOG_TAG "LscMgrCustomUtil"

#include <LscUtil.h>
#include <aaa_hal_private.h>
#include <mtkcam-core/aaa/lsc_mgr/lsc_api/LscMgrCustom.h>
#include <mtkcam-core/aaa/lsc_mgr/lsc_util/lsc_tbl/TransformTableUtil.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>

#include <memory>
#include <mutex>
#include <string>
#include <vector>

inline static void setDebugTag(SHADING_DEBUG_INFO_T& a_rCamDebugInfo,
                               uint32_t a_u4ID,
                               int32_t a_i4Value) {
  a_rCamDebugInfo.Tag[a_u4ID].u4FieldID =
      AAATAG(AAA_DEBUG_SHADING_MODULE_ID, a_u4ID, 0);
  a_rCamDebugInfo.Tag[a_u4ID].u4FieldValue = a_i4Value;
}

void LscMgrCustom::setDebugInfo(SHADING_DEBUG_INFO_T& rShadingDbgInfo) {
  LSC_LOG_IF(true);
  ::memset(&rShadingDbgInfo, 0, sizeof(rShadingDbgInfo));

  // fill EXIF data for shading; SHAD_TAG_VERSION = 0; SHAD_TAG_END = 341
  int value = 0;
  for (int i = SHAD_TAG_VERSION; i <= SHAD_TAG_END; i++) {
    value = i;
    setDebugTag(rShadingDbgInfo, i, value);
  }
  LSC_LOG("SHAD_TAG_VERSION(%d), SHAD_TAG_END(%d), value(%d)", SHAD_TAG_VERSION,
          SHAD_TAG_END, value);
}

bool LscMgrCustom::dumpData(const std::vector<uint8_t>& data,
                            const std::string& postfix) {
  char strFileName[512] = {'\0'};
  LSC_SNPRINTF(strFileName, 512,
               "/data/vendor/camera_dump/shading_custom/"
               "count%06d_sensor%02d_frame%04d_mode%02d_%s.bin",
               m_dumpDataCount, m_sensorIdx, m_u4FrmId, m_sensorMode,
               postfix.c_str());

  FILE* fpdebug = nullptr;
  fpdebug = fopen(strFileName, "w");
  if (fpdebug == nullptr) {
    LSC_LOG("Can't open: %s", strFileName);
    return false;
  }

  const uint8_t* address = data.data();
  uint32_t size = data.size() * sizeof(uint8_t);
  if (!fwrite(address, size, 1, fpdebug)) {
    LSC_ERR("Dump Error");
    if (fclose(fpdebug) < 0) {
      LSC_ERR("fclose Error");
      return false;
    }
    return false;
  }
  LSC_LOG("Dump data(%p) with size(%d) to: %s", address, size, strFileName);
  if (fclose(fpdebug) < 0) {
    LSC_ERR("fclose Error");
    return false;
  }

  m_dumpDataCount++;

  return true;
}

void LscMgrCustom::setAndDumpTable(const std::string& postfix) {
  m_CurTblForHW.setConfig(m_width, m_height, DEFAULT_GRID_X_SIZE,
                          DEFAULT_GRID_Y_SIZE);
  m_CurTblForHW.setData(m_resultCoefTable.data(), m_CurTblForHW.getSize());
  char strFileName[512] = {'\0'};
  LSC_SNPRINTF(
      strFileName, 512,
      "/data/vendor/camera_dump/shading_custom/"
      "count%06d_sensor%02d_frame%04d_mode%02d_w%dxh%d_x%dxy%d_coef_%s.tbl",
      m_dumpTableCount, m_sensorIdx, m_u4FrmId, m_sensorMode, m_width, m_height,
      DEFAULT_GRID_X_SIZE, DEFAULT_GRID_Y_SIZE, postfix.c_str());
  m_CurTblForHW.dump(strFileName);
  m_dumpTableCount++;
  return;
}
