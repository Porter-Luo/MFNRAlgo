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
#define LOG_TAG "LscMgrImp_cal"

#include <LscUtil.h>
#include <mtkcam-interfaces/def/PriorityDefs.h>
#include "LscMgrImp.h"

// algorithm
#include <memory>
#include <vector>
static std::mutex g_algo_mutex;
#define DEFAULT_OTP_NUM 13

void LscMgrImp::loadEEPromDataFlow() {
  if (m_p_otp->state == E_LSC_WITH_MTK_OTP) {
    ILscTable::TBL_BAYER_T eBayerGain = ILscTable::BAYER_B;
    const CAM_CAL_LSC_MTK_TYPE& rMtkLsc = m_p_otp->data.LscTable.MtkLcsData;
    int32_t i4W = m_rSensorCropWin[m_eFullSensorMode].u4W;
    int32_t i4H = m_rSensorCropWin[m_eFullSensorMode].u4H;
    uint32_t u4XNum = ((rMtkLsc.CapIspReg[1] >> 28) & 0x0000000F);
    uint32_t u4YNum = ((rMtkLsc.CapIspReg[1] >> 12) & 0x0000000F);
    uint32_t u4BlkW = ((rMtkLsc.CapIspReg[1] >> 16) & 0x00000FFF);
    uint32_t u4BlkH = (rMtkLsc.CapIspReg[1] & 0x00000FFF);
    uint32_t u4LastW = ((rMtkLsc.CapIspReg[3] >> 16) & 0x00000FFF);
    uint32_t u4LastH = (rMtkLsc.CapIspReg[3] & 0x00000FFF);
    LSC_LOG_IF(m_i4LogEn,
               "Unit table: u4XNum(%d), u4YNum(%d), u4BlkW(%d), u4BlkH(%d), "
               "u4LastW(%d), u4LastH(%d)",
               u4XNum, u4YNum, u4BlkW, u4BlkH, u4LastW, u4LastH);

    // XNum, YNum, BlkW, BlkH must be greater than zero. LastW,LastH can be
    // zero.
    if ((u4XNum != DEFAULT_OTP_NUM) || (u4YNum != DEFAULT_OTP_NUM) ||
        (u4BlkW < 1) || (u4BlkH < 1)) {
      LSC_ERR(
          "Wrong unit table configuration loaded from the OTP memory: "
          "CapIspReg[1] = 0x%08x and CapIspReg[3] = 0x%08x",
          rMtkLsc.CapIspReg[1], rMtkLsc.CapIspReg[3]);
      m_p_otp->state = E_LSC_OTP_ERROR;
      return;
    } else {
      LSC_LOG_IF(m_i4LogEn,
                 "Correct unit table configuration loaded from the OTP memory: "
                 "CapIspReg[1] = 0x%08x and CapIspReg[3] = 0x%08x",
                 rMtkLsc.CapIspReg[1], rMtkLsc.CapIspReg[3]);
    }

    eBayerGain =
        (ILscTable::TBL_BAYER_T)m_prShadingLut->SensorGoldenCalTable.PixId;
    ILscTable::TBL_BAYER_T eBayerFromOtp =
        (ILscTable::TBL_BAYER_T)(rMtkLsc.PreviewWH >> 16 & 0x3);
    if (m_prShadingLut->SensorGoldenCalTable.IspLSCReg[0]) {
      LSC_LOG("Force use bayer order in sql (%d)", eBayerGain);
    } else if (eBayerGain != eBayerFromOtp) {
      bool forceAssert = NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.otpcheck.enable", 1);
      forceAssert = forceAssert && (m_db_sensor_name != "default_sensor");

      if (forceAssert) {
        LSC_ASSERT_CHECK_FAIL(
            "Wrong OTP configuration in sensor(%d/%s)! please check otp "
            "bayer order! "
            "Bayer order in sql(%d), Bayer order in "
            "otp(%d)\nCRDISPATCH_KEY:Otp_Info_check",
            m_i4SensorIdx, m_db_sensor_name.c_str(), eBayerGain, eBayerFromOtp);
      } else {
        LSC_ERR(
            "Wrong OTP configuration in sensor(%d/%s)! please check otp "
            "bayer order! "
            "Bayer order in sql(%d), Bayer order in otp(%d)",
            m_i4SensorIdx, m_db_sensor_name.c_str(), eBayerGain, eBayerFromOtp);
      }

      m_p_otp->state = E_LSC_OTP_ERROR;
      return;
    }
    // init unit gain
    m_pUnit = std::make_shared<ILscTbl>(ILscTable::GAIN_FIXED);
    m_pUnit->setBayer(eBayerGain);
    m_pUnit->setConfig(i4W, i4H, u4XNum + 2, u4YNum + 2);

    m_pUnit->setData(rMtkLsc.CapTable, MAX_MTK_SHADING_SLIM_TABLE_SIZE);

    // init golden gain
    u4XNum = ((m_prShadingLut->SensorGoldenCalTable.IspLSCReg[1] >> 28) &
              0x0000000F);
    u4YNum = ((m_prShadingLut->SensorGoldenCalTable.IspLSCReg[1] >> 12) &
              0x0000000F);
    u4BlkW = ((m_prShadingLut->SensorGoldenCalTable.IspLSCReg[1] >> 16) &
              0x00000FFF);
    u4BlkH = (m_prShadingLut->SensorGoldenCalTable.IspLSCReg[1] & 0x00000FFF);
    u4LastW = ((m_prShadingLut->SensorGoldenCalTable.IspLSCReg[3] >> 16) &
               0x00000FFF);
    u4LastH = (m_prShadingLut->SensorGoldenCalTable.IspLSCReg[3] & 0x00000FFF);
    if ((u4XNum != DEFAULT_OTP_NUM) || (u4YNum != DEFAULT_OTP_NUM) ||
        (u4BlkW < 1) || (u4BlkH < 1)) {
      LSC_ERR(
          "Wrong golden table configuration loaded from the golden OTP memory: "
          "CapIspReg[1] = 0x%08x and CapIspReg[3] = 0x%08x",
          m_prShadingLut->SensorGoldenCalTable.IspLSCReg[1],
          m_prShadingLut->SensorGoldenCalTable.IspLSCReg[3]);
      m_p_otp->state = E_LSC_OTP_ERROR;
      return;
    }
    LSC_LOG(
        "Golden table: u4XNum(%d), u4YNum(%d), u4BlkW(%d), u4BlkH(%d), "
        "u4LastW(%d), u4LastH(%d)",
        u4XNum, u4YNum, u4BlkW, u4BlkH, u4LastW, u4LastH);
    m_pGolden = std::make_shared<ILscTbl>(ILscTable::GAIN_FIXED);
    m_pGolden->setBayer(eBayerGain);
    m_pGolden->setConfig(i4W, i4H, u4XNum + 2, u4YNum + 2);
    m_pGolden->setData(m_prShadingLut->SensorGoldenCalTable.GainTable,
                       sizeof(m_prShadingLut->SensorGoldenCalTable.GainTable));
    if (m_bdump) {
      char strFileName[512] = {'\0'};
      LSC_SNPRINTF(strFileName, 512,
                   "/data/vendor/camera_dump/shading_otp/%d_unit_%dx%d_%d.otp",
                   m_i4SensorIdx, m_pUnit->getConfig().i4GridX,
                   m_pUnit->getConfig().i4GridY, m_pUnit->getBayer());
      m_pUnit->dump(strFileName);
      LSC_SNPRINTF(
          strFileName, 512,
          "/data/vendor/camera_dump/shading_otp/%d_golden_%dx%d_%d.otp",
          m_i4SensorIdx, m_pGolden->getConfig().i4GridX,
          m_pGolden->getConfig().i4GridY, m_pGolden->getBayer());
      m_pGolden->dump(strFileName);
      LSC_LOG("Dump table for Golden and Unit OTP");
    }
  }
}

bool LscMgrImp::doShadingAlign() {
  int i4Ret = 0;
  std::unique_ptr<uint8_t[]> workingBuffer =
      std::make_unique<uint8_t[]>(m_lscWorkBufSize.out_trans_work_buf_size);

  if (!workingBuffer) {
    LSC_ASSERT(workingBuffer != nullptr, "Fail to allocate workingBuffer");
    return false;
  }

  for (int j = 0; j < E_LSC_OTP_ALIGN_NUM; j++) {
    int32_t i4Ret = 0;
    ILscTbl tmpInput(m_pCapLscTbl[j]);  // make a copy in case of error
    SHADING_ALIGN_CONF rSdAlignCfg;
    rSdAlignCfg.en_log = m_LogEnAlg;

    ::memset(workingBuffer.get(), 0,
             m_lscWorkBufSize.out_trans_work_buf_size * sizeof(uint8_t));
    LSC_LOG("workingBuffer(%p)", workingBuffer.get());
    // check input golden gain, unit gain, and golden hw table
    if (NSIspTuning::ILscTable::GAIN_FIXED != m_pGolden->getType() ||
        NSIspTuning::ILscTable::GAIN_FIXED != m_pUnit->getType()) {
      LSC_ERR("Not supported types (%d,%d)", m_pGolden->getType(),
              m_pUnit->getType());
      i4Ret = -2;
    }

    NSIspTuning::ILscTable::Config rCfg = m_pCapLscTbl[j].getConfig();
    NSIspTuning::ILscTable::Config rGolgenCfg = m_pGolden->getConfig();
    NSIspTuning::ILscTable::Config rUnitCfg = m_pUnit->getConfig();
    ILscTbl tmpGolden = *m_pGolden;
    ILscTbl tmpUnit = *m_pUnit;

    rSdAlignCfg.working_buff_addr = workingBuffer.get();
    rSdAlignCfg.working_buff_size = m_lscWorkBufSize.out_trans_work_buf_size;

    // nvram data
    rSdAlignCfg.atNVRAM_LSC_info.SHADING_DATA = m_prShadingLut;
    rSdAlignCfg.atNVRAM_LSC_info.ZoomLensPara = m_prZoomLensPara;
    rSdAlignCfg.atNVRAM_LSC_info.TSF_extend_para = m_prTsfExtPara;

    rSdAlignCfg.golden.img_width = rCfg.i4ImgWd;
    rSdAlignCfg.golden.img_height = rCfg.i4ImgHt;
    rSdAlignCfg.golden.offset_x = 0;
    rSdAlignCfg.golden.offset_y = 0;
    rSdAlignCfg.golden.crop_width = rCfg.i4ImgWd;
    rSdAlignCfg.golden.crop_height = rCfg.i4ImgHt;
    rSdAlignCfg.golden.bayer = (BAYER_ID_T)m_pGolden->getBayer();
    rSdAlignCfg.golden.grid_x = rGolgenCfg.i4GridX;
    rSdAlignCfg.golden.grid_y = rGolgenCfg.i4GridY;
    rSdAlignCfg.golden.data_type = SHADING_TYPE_GAIN;
    rSdAlignCfg.golden.table =
        reinterpret_cast<uint32_t*>(tmpGolden.editData());

    rSdAlignCfg.cali.img_width = rCfg.i4ImgWd;
    rSdAlignCfg.cali.img_height = rCfg.i4ImgHt;
    rSdAlignCfg.cali.offset_x = 0;
    rSdAlignCfg.cali.offset_y = 0;
    rSdAlignCfg.cali.crop_width = rCfg.i4ImgWd;
    rSdAlignCfg.cali.crop_height = rCfg.i4ImgHt;
    rSdAlignCfg.cali.bayer = (BAYER_ID_T)m_pUnit->getBayer();
    rSdAlignCfg.cali.grid_x = rUnitCfg.i4GridX;
    rSdAlignCfg.cali.grid_y = rUnitCfg.i4GridY;
    rSdAlignCfg.cali.data_type = SHADING_TYPE_GAIN;
    rSdAlignCfg.cali.table = reinterpret_cast<uint32_t*>(tmpUnit.editData());

    rSdAlignCfg.input.img_width = rCfg.i4ImgWd;
    rSdAlignCfg.input.img_height = rCfg.i4ImgHt;
    rSdAlignCfg.input.offset_x = 0;
    rSdAlignCfg.input.offset_y = 0;
    rSdAlignCfg.input.crop_width = rCfg.i4ImgWd;
    rSdAlignCfg.input.crop_height = rCfg.i4ImgHt;
    rSdAlignCfg.input.bayer = (BAYER_ID_T)tmpInput.getBayer();
    rSdAlignCfg.input.grid_x = rCfg.i4GridX;           // Golden Coef
    rSdAlignCfg.input.grid_y = rCfg.i4GridY;           // Golden Coef
    rSdAlignCfg.input.data_type = SHADING_TYPE_COEFF;  // coef
    rSdAlignCfg.input.table =
        reinterpret_cast<uint32_t*>(tmpInput.editData());  // Golden Coef

    rSdAlignCfg.output.img_width = rCfg.i4ImgWd;
    rSdAlignCfg.output.img_height = rCfg.i4ImgHt;
    rSdAlignCfg.output.offset_x = 0;                // crop
    rSdAlignCfg.output.offset_y = 0;                // crop
    rSdAlignCfg.output.crop_width = rCfg.i4ImgWd;   // crop
    rSdAlignCfg.output.crop_height = rCfg.i4ImgHt;  // crop
    rSdAlignCfg.output.bayer = (BAYER_ID_T)m_pCapLscTbl[j].getBayer();
    rSdAlignCfg.output.grid_x = rCfg.i4GridX;           // Golden Coef
    rSdAlignCfg.output.grid_y = rCfg.i4GridY;           // Golden Coef
    rSdAlignCfg.output.data_type = SHADING_TYPE_COEFF;  // coef
    rSdAlignCfg.output.table =
        reinterpret_cast<uint32_t*>(m_pCapLscTbl[j].editData());  // Golden Coef

    rSdAlignCfg.GU_output.img_width = rCfg.i4ImgWd;
    rSdAlignCfg.GU_output.img_height = rCfg.i4ImgHt;
    rSdAlignCfg.GU_output.offset_x = 0;
    rSdAlignCfg.GU_output.offset_y = 0;
    rSdAlignCfg.GU_output.crop_width = rCfg.i4ImgWd;
    rSdAlignCfg.GU_output.crop_height = rCfg.i4ImgHt;
    rSdAlignCfg.GU_output.bayer = (BAYER_ID_T)m_pGolden->getBayer();
    rSdAlignCfg.GU_output.grid_x = rCfg.i4GridX;
    rSdAlignCfg.GU_output.grid_y = rCfg.i4GridY;
    rSdAlignCfg.GU_output.data_type = SHADING_TYPE_COEFF;
    rSdAlignCfg.GU_output.table =
        reinterpret_cast<uint32_t*>(m_GUAlignTbl.editData());

    switch (m_p_otp->data.TableRotation) {
      default:
      case 0:
        rSdAlignCfg.afn = SHADING_AFN_R0D;
        break;
      case 1:
        rSdAlignCfg.afn = SHADING_AFN_R180D;
        break;
      case 2:
        rSdAlignCfg.afn = SHADING_AFN_MIRROR;
        break;
      case 3:
        rSdAlignCfg.afn = SHADING_AFN_FLIP;
        break;
    }

    LSC_RESULT result = S_LSC_CONVERT_OK;

    g_algo_mutex.lock();
    result = m_ShadingTrans.shading_align_golden(rSdAlignCfg);
    g_algo_mutex.unlock();

    if (S_LSC_CONVERT_OK != result) {
      LSC_ERR("Align Error(%d)", result);
      i4Ret = -1;
    } else {
      if (m_bdump) {
        char strFileName[512] = {'\0'};
        LSC_SNPRINTF(strFileName, 512,
                     "/data/vendor/camera_dump/shading_align/"
                     "sensor_%d_align_in_cap_%d_%dx%d_%dx%d.tbl",
                     m_i4SensorIdx, j, rCfg.i4GridX, rCfg.i4GridY, rCfg.i4ImgWd,
                     rCfg.i4ImgHt);
        tmpInput.dump(strFileName);
        LSC_SNPRINTF(strFileName, 512,
                     "/data/vendor/camera_dump/shading_align/"
                     "sensor_%d_align_out_cap_%d_%dx%d_%dx%d.tbl",
                     m_i4SensorIdx, j, rCfg.i4GridX, rCfg.i4GridY, rCfg.i4ImgWd,
                     rCfg.i4ImgHt);
        m_pCapLscTbl[j].dump(strFileName);
        LSC_LOG("Dump table for OTP aligned table");
      }
      LSC_LOG("Align done.");
    }

    if (0 != i4Ret) {
      LSC_ERR("Fail to do shading align (%d), ct(%d), restore table", i4Ret, j);
      m_pCapLscTbl[j] = tmpInput;
    }
  }
  return (i4Ret == 0);
}

void LscMgrImp::doShadingTrfm() {
  LSC_LOG_BEGIN("MTK 1-to-3 Crop Transform");
  bool fgRet = true;
  int32_t iFailCnt = 0;
  int32_t i4Scn = m_eSensorMode;
  const ILscTable::TransformCfg_T& rTrfm = m_rCurTrfmCfg;

  for (uint32_t j = 0; j < SHADING_SUPPORT_CT_NUM; j++) {
    shadingTrfmCore(m_CurLscTbl[j], m_pCapLscTbl[j], m_rCurTrfmCfg);
  }

  m_curGoldenHwTbl = m_GoldenHwTbl;
  shadingTrfmCore(m_curGoldenHwTbl, m_GoldenHwTbl, m_rCurTrfmCfg);

  if (m_eAlignFlag == E_LSC_ALIGN_MTK_OTP_ALIGN_OK) {
    m_curGUAlignTbl = m_GUAlignTbl;
    shadingTrfmCore(m_curGUAlignTbl, m_GUAlignTbl, m_rCurTrfmCfg);
  }

  if (m_bdump) {
    LSC_LOG("Dump table for shading transform");
    char strFile[512] = {'\0'};
    LSC_SNPRINTF(
        strFile, 512,
        "/data/vendor/camera_dump/shading_trfm/sensor_%d_trfm_in_%d.tbl",
        m_i4SensorIdx, i4Scn);
    m_pCapLscTbl[E_LSC_HIGH_COLOR_TEMPERATURE].dump(strFile);

    LSC_SNPRINTF(
        strFile, 512,
        "/data/vendor/camera_dump/shading_trfm/sensor_%d_trfm_out_%d.tbl",
        m_i4SensorIdx, i4Scn);
    m_CurLscTbl[E_LSC_HIGH_COLOR_TEMPERATURE].dump(strFile);
    LSC_LOG("Dump table for shading transform table");

    LSC_SNPRINTF(
        strFile, 512,
        "/data/vendor/camera_dump/shading_trfm/sensor_%d_trfm_golden_%d.tbl",
        m_i4SensorIdx, i4Scn);
    m_curGoldenHwTbl.dump(strFile);

    LSC_SNPRINTF(
        strFile, 512,
        "/data/vendor/camera_dump/shading_trfm/sensor_%d_trfm_gu_in_%d.tbl",
        m_i4SensorIdx, i4Scn);
    m_GUAlignTbl.dump(strFile);
    LSC_SNPRINTF(strFile, 512,
                 "/data/vendor/camera_dump/shading_trfm/"
                 "sensor_%d_trfm_gu_out_%d.tbl",
                 m_i4SensorIdx, i4Scn);
    m_curGUAlignTbl.dump(strFile);
  }
}

void LscMgrImp::shadingTrfmCore(ILscTbl& rTarget,
                                ILscTbl& rCapTbl,
                                const ILscTable::TransformCfg_T& rTrfmCfg) {
  NSIspTuning::ILscTable::Config rCfg = rCapTbl.getConfig();
  LSC_RESULT result = S_LSC_CONVERT_OK;
  SHADING_TRFM_CONF rTrfmConf;
  rTrfmConf.en_log = m_LogEnAlg;
  const ILscTable::TransformCfg_T& rTrfm = rTrfmCfg;

  LSC_LOG(
      "Input (%d x %d) -> Output (%d x %d) -> Grid(%dx%d), Crop(%d,%d,%d,%d)",
      rCapTbl.getConfig().i4ImgWd, rCapTbl.getConfig().i4ImgHt, rTrfm.u4ResizeW,
      rTrfm.u4ResizeH, rTrfm.u4GridX, rTrfm.u4GridY, rTrfm.u4X, rTrfm.u4Y,
      rTrfm.u4W, rTrfm.u4H);
  std::unique_ptr<uint8_t[]> workingBuffer =
      std::make_unique<uint8_t[]>(m_lscWorkBufSize.out_trans_work_buf_size);

  if (!workingBuffer) {
    LSC_ASSERT(workingBuffer != nullptr, "Fail to allocate workingBuffer");
    return;
  }

  ::memset(workingBuffer.get(), 0,
           m_lscWorkBufSize.out_trans_work_buf_size * sizeof(uint8_t));
  LSC_LOG("workingBuffer(%p)", workingBuffer.get());

  if (!rTarget.setConfig(rTrfm.u4W, rTrfm.u4H, rTrfm.u4GridX, rTrfm.u4GridY)) {
    LSC_ERR("resize(%d,%d), grid(%d,%d), crop(%d,%d,%d,%d)", rTrfm.u4ResizeW,
            rTrfm.u4ResizeH, rTrfm.u4GridX, rTrfm.u4GridY, rTrfm.u4X, rTrfm.u4Y,
            rTrfm.u4W, rTrfm.u4H);
    rTarget = rCapTbl;
    rTarget.setConfig(rTrfmCfg.u4W, rTrfmCfg.u4H, rTrfmCfg.u4GridX,
                      rTrfmCfg.u4GridY);
    return;
  }
  rTarget.setBayer(rCapTbl.getBayer());

  rTrfmConf.working_buff_addr = workingBuffer.get();
  rTrfmConf.working_buff_size = m_lscWorkBufSize.out_trans_work_buf_size;
  rTrfmConf.afn = SHADING_AFN_R0D;

  rTrfmConf.input.img_width = rCfg.i4ImgWd;
  rTrfmConf.input.img_height = rCfg.i4ImgHt;
  rTrfmConf.input.offset_x = 0;
  rTrfmConf.input.offset_y = 0;
  rTrfmConf.input.crop_width = rCfg.i4ImgWd;
  rTrfmConf.input.crop_height = rCfg.i4ImgHt;
  rTrfmConf.input.bayer = (BAYER_ID_T)rCapTbl.getBayer();
  rTrfmConf.input.grid_x = rCfg.i4GridX;  // Input gain
  rTrfmConf.input.grid_y = rCfg.i4GridY;  // Input gain
  rTrfmConf.input.table =
      reinterpret_cast<uint32_t*>(rCapTbl.editData());  // Input gain
  rTrfmConf.input.data_type = (rCapTbl.getType() == ILscTable::HWTBL)
                                  ? SHADING_TYPE_COEFF
                                  : SHADING_TYPE_GAIN;

  rTrfmConf.output.img_width =
      rTrfm.u4ResizeW;  // output width, resize from input width
  rTrfmConf.output.img_height =
      rTrfm.u4ResizeH;  // output height, resize from input height
  rTrfmConf.output.offset_x = rTrfm.u4X;     // crop
  rTrfmConf.output.offset_y = rTrfm.u4Y;     // crop
  rTrfmConf.output.crop_width = rTrfm.u4W;   // crop
  rTrfmConf.output.crop_height = rTrfm.u4H;  // crop
  rTrfmConf.output.bayer = (BAYER_ID_T)rTarget.getBayer();
  rTrfmConf.output.grid_x = rTrfm.u4GridX;  // output gain (alwasy 16x16)
  rTrfmConf.output.grid_y = rTrfm.u4GridY;  // output gain
  rTrfmConf.output.table =
      reinterpret_cast<uint32_t*>(rTarget.editData());  // output gain
  rTrfmConf.output.data_type = (rTarget.getType() == ILscTable::HWTBL)
                                   ? SHADING_TYPE_COEFF
                                   : SHADING_TYPE_GAIN;

  LSC_LOG("in(img_w/h:%d/%d offs_x/y:%d/%d crop_w/h:%d/%d "
      "w_addr:%p w_size:%d afn:%d bayer:%d grid_x/y:%d/%d type:%d )"
      "out(img_w/h:%d/%d offs_x/y:%d/%d crop_w/h:%d/%d "
      "bayer:%d grid_x/y:%d/%d type:%d )",
      rTrfmConf.input.img_width,
      rTrfmConf.input.img_height,
      rTrfmConf.input.offset_x,
      rTrfmConf.input.offset_y,
      rTrfmConf.input.crop_width,
      rTrfmConf.input.crop_height,
      rTrfmConf.working_buff_addr,
      rTrfmConf.working_buff_size,
      rTrfmConf.afn,
      rTrfmConf.input.bayer,
      rTrfmConf.input.grid_x,
      rTrfmConf.input.grid_y,
      rTrfmConf.input.data_type,
      rTrfmConf.output.img_width,
      rTrfmConf.output.img_height,
      rTrfmConf.output.offset_x,
      rTrfmConf.output.offset_y,
      rTrfmConf.output.crop_width,
      rTrfmConf.output.crop_height,
      rTrfmConf.output.bayer,
      rTrfmConf.output.grid_x,
      rTrfmConf.output.grid_y,
      rTrfmConf.output.data_type);

  g_algo_mutex.lock();
  result = m_ShadingTrans.shading_transform_unpacked(rTrfmConf);
  g_algo_mutex.unlock();

  if (S_LSC_CONVERT_OK != result) {
    LSC_ASSERT(S_LSC_CONVERT_OK == result, "shading_transform failed!");
  } else {
    LSC_LOG("Transform done.");
  }
}

void LscMgrImp::reformTbl(REFORM_TBL_CFG_T& rReformTblCfg, bool& fgResetTsf) {
  // set tsf table base on different sensor mode change
  LSC_LOG("LSC Reform Table");
  ILscTable::Config preTblCfg = rReformTblCfg.oldTblCfg;
  ILscTable::Config curTblCfg = rReformTblCfg.newSensorModeBaseTbl.getConfig();
  ILscTable::TransformCfg_T oldTrfmCfg = rReformTblCfg.oldTrfmCfg;
  ILscTable::TransformCfg_T newTrfmCfg = rReformTblCfg.newTrfmCfg;

  LSC_ASSERT((oldTrfmCfg.u4ResizeW != 0) && (oldTrfmCfg.u4ResizeH != 0) &&
                 (newTrfmCfg.u4ResizeW != 0) && (newTrfmCfg.u4ResizeH != 0) &&
                 (preTblCfg.i4ImgHt != 0) && (curTblCfg.i4ImgWd != 0),
             "Transfrom width or height = 0");

  float fpreCropRtoX = static_cast<float>(oldTrfmCfg.u4X) /
                       static_cast<float>(oldTrfmCfg.u4ResizeW);
  float fpreCropRtoY = static_cast<float>(oldTrfmCfg.u4Y) /
                       static_cast<float>(oldTrfmCfg.u4ResizeH);

  float fCropRtoX = static_cast<float>(newTrfmCfg.u4X) /
                    static_cast<float>(newTrfmCfg.u4ResizeW);
  float fCropRtoY = static_cast<float>(newTrfmCfg.u4Y) /
                    static_cast<float>(newTrfmCfg.u4ResizeH);

  float fRto = (static_cast<float>(preTblCfg.i4ImgWd * curTblCfg.i4ImgHt)) /
               (static_cast<float>(preTblCfg.i4ImgHt * curTblCfg.i4ImgWd));
  float fMax = 1.0f + (1.0f / 80.0f);
  float fMin = 1.0f - (1.0f / 80.0f);
  LSC_LOG(
      "cur crop ratio (x, y): (%.2f, %.2f), to crop ratio (x, y): (%.2f, "
      "%.2f)",
      fpreCropRtoX, fpreCropRtoY, fCropRtoX, fCropRtoY);

  bool fgAspectChg =
      (fRto > fMax) || (fRto < fMin) ||
      (ABS(static_cast<float>(fpreCropRtoX - fCropRtoX)) > 0.0) ||
      (ABS(static_cast<float>(fpreCropRtoY - fCropRtoY)) > 0.0);

  uint32_t old_img_w = 0, old_img_h = 0;
  uint32_t new_img_w = 0, new_img_h = 0;
  getRawSize(rReformTblCfg.old_sensor_mode, m_rSensorCropWin,
             m_u4NumSensorModes, old_img_w, old_img_h);
  getRawSize(rReformTblCfg.new_sensor_mode, m_rSensorCropWin,
             m_u4NumSensorModes, new_img_w, new_img_h);

  // tuning parameter, 300(=3x), chnage ratio >= 3x use same sensor fov,
  // chnage ratio < 3x merge preview sensor fov info
  int32_t merge_thres = NSCam::Utils::Properties::property_get_int32(
                        "vendor.lscreformtbl.merge_thres", 300);

  // change_ratio  = 100(=1x) means no change
  int change_ratio_w = 100 * new_img_w / old_img_w;
  int change_ratio_h = 100 * new_img_h / old_img_h;
  int change_ratio_all = change_ratio_w * change_ratio_h / 100;

  bool use_last_table = (change_ratio_all > merge_thres);

  ILscTbl& last_tbl = m_lastTbl[rReformTblCfg.new_sensor_mode];
  ILscTable::Config cfg = last_tbl.getConfig();
  bool last_tbl_valid = (cfg.i4ImgWd != 0 && cfg.i4ImgHt != 0);

  // Do merge and crop when full size change
  bool is_full_size_change = IS_FULL_SIZE_CHANGE(
      rReformTblCfg.old_sensor_mode, rReformTblCfg.new_sensor_mode);

  LSC_LOG("sensor_mode(%d->%d) w/h( %dx%d -> %dx%d ) change_ratio_all(%d) "
          "merge_thres(%d) use_last_table(%d) last_tbl(%dx%d) "
          "is_full_size_change(%d)",
          rReformTblCfg.old_sensor_mode, rReformTblCfg.new_sensor_mode,
          old_img_w, old_img_h, new_img_w, new_img_h,
          change_ratio_all, merge_thres, use_last_table,
          cfg.i4ImgWd, cfg.i4ImgHt, is_full_size_change);

  if (use_last_table && last_tbl_valid) {
    LSC_LOG("Using the last table of the sensor mode");
    rReformTblCfg.transformedTbl = m_lastTbl[rReformTblCfg.new_sensor_mode];
  } else if (is_full_size_change) {
    LSC_LOG("reform mergeAndCrop by full size change");
    ILscTbl rTbl = rReformTblCfg.curTblForHW;
    mergeAndCrop(rTbl, rReformTblCfg.newSensorModeBaseTbl,
                 rReformTblCfg.transformedTbl);
  } else if (fgAspectChg) {
    uint32_t u4CapW = 0, u4CapH = 0;
    getRawSize((SENSOR_SCENARIO_ID_ENUM)m_eFullSensorMode, m_rSensorCropWin,
               m_u4NumSensorModes, u4CapW, u4CapH);
    ILscTable::TransformCfg_T rTrfmA = rReformTblCfg.oldTrfmCfg;
    ILscTable::TransformCfg_T rTrfmB = rReformTblCfg.newTrfmCfg;
    // FOV of A in full sensor resolution (crop without resize)
    rTrfmA.u4X = rTrfmA.u4X * u4CapW / rTrfmA.u4ResizeW;
    rTrfmA.u4Y = rTrfmA.u4Y * u4CapH / rTrfmA.u4ResizeH;
    rTrfmA.u4W = rTrfmA.u4W * u4CapW / rTrfmA.u4ResizeW;
    rTrfmA.u4H = rTrfmA.u4H * u4CapH / rTrfmA.u4ResizeH;
    rTrfmA.u4ResizeW = u4CapW;
    rTrfmA.u4ResizeH = u4CapH;

    // FOV of B in full sensor resolution (crop without resize)
    rTrfmB.u4X = rTrfmB.u4X * u4CapW / rTrfmB.u4ResizeW;
    rTrfmB.u4Y = rTrfmB.u4Y * u4CapH / rTrfmB.u4ResizeH;
    rTrfmB.u4W = rTrfmB.u4W * u4CapW / rTrfmB.u4ResizeW;
    rTrfmB.u4H = rTrfmB.u4H * u4CapH / rTrfmB.u4ResizeH;
    // Output resize w/h use to remap bining case. if no bining, must be equal
    // to Input w/h.
    rTrfmB.u4ResizeW = rTrfmA.u4W;
    rTrfmB.u4ResizeH = rTrfmA.u4H;

    LSC_LOG(
        "rTrfmA (X:%d, Y:%d, WxH:%d x %d, ResizeWxH:%d x %d)"
        "rTrfmB (X:%d, Y:%d, WxH:%d x %d, ResizeWxH:%d x %d)",
        rTrfmA.u4X, rTrfmA.u4Y, rTrfmA.u4W, rTrfmA.u4H, rTrfmA.u4ResizeW,
        rTrfmA.u4ResizeH, rTrfmB.u4X, rTrfmB.u4Y, rTrfmB.u4W, rTrfmB.u4H,
        rTrfmB.u4ResizeW, rTrfmB.u4ResizeH);

    if ((rTrfmB.u4X >= rTrfmA.u4X) && (rTrfmB.u4Y >= rTrfmA.u4Y) &&
        ((rTrfmA.u4X + rTrfmA.u4W) >= (rTrfmB.u4X + rTrfmB.u4W)) &&
        ((rTrfmA.u4Y + rTrfmA.u4H) >= (rTrfmB.u4Y + rTrfmB.u4H))) {
      LSC_LOG("reform transform");
      ILscTbl rTbl = rReformTblCfg.curTblForHW;
      // set rTbl config to full fov transform config
      rTbl.setConfig(rTrfmA.u4W, rTrfmA.u4H, rTrfmA.u4GridX, rTrfmA.u4GridY);
      rTrfmB.u4X = rTrfmB.u4X - rTrfmA.u4X;
      rTrfmB.u4Y = rTrfmB.u4Y - rTrfmA.u4Y;
      if (m_bdump) {
        char strFile[512] = {'\0'};
        LSC_SNPRINTF(strFile, 512,
                     "/data/vendor/camera_dump/shading_reform/"
                     "sensor_%d_shading_trans_tbl_in.tbl",
                     m_i4SensorIdx);
        rTbl.dump(strFile);
      }
      shadingTrfmCore(rReformTblCfg.transformedTbl, rTbl, rTrfmB);
      if (m_bdump) {
        char strFile[512] = {'\0'};
        LSC_SNPRINTF(strFile, 512,
                     "/data/vendor/camera_dump/shading_reform/"
                     "sensor_%d_shading_trans_tbl_out.tbl",
                     m_i4SensorIdx);
        rReformTblCfg.transformedTbl.dump(strFile);
      }
    } else {
      LSC_LOG("reform mergeAndCrop");
      ILscTbl rTbl = rReformTblCfg.curTblForHW;
      mergeAndCrop(rTbl, rReformTblCfg.newSensorModeBaseTbl,
                   rReformTblCfg.transformedTbl);
    }
    fgResetTsf = true;
  } else {
    LSC_LOG("No aspect change, use previous table");
    rReformTblCfg.transformedTbl = rReformTblCfg.curTblForHW;
    rReformTblCfg.transformedTbl.setConfig(
        rReformTblCfg.newSensorModeBaseTbl.getConfig());
    fgResetTsf = false;
  }
  m_lastTbl[rReformTblCfg.old_sensor_mode] = rReformTblCfg.curTblForHW;
}
bool LscMgrImp::mergeAndCrop(ILscTbl& src, ILscTbl& rbaseTbl, ILscTbl& output) {
  LSC_MERGE_TBL_STRUCT merge_tbl_data = {};
  auto& cfg = merge_tbl_data.lsc_config;
  int* hwtbl_use_G = reinterpret_cast<int*>(rbaseTbl.editData());
  int* hwtbl_use_RGBG = reinterpret_cast<int*>(src.editData());
  int* hwtbl_merge = reinterpret_cast<int*>(output.editData());

  std::unique_ptr<uint8_t[]> workingBuffer_transform =
      std::make_unique<uint8_t[]>(m_lscWorkBufSize.out_trans_work_buf_size);

  std::unique_ptr<uint8_t[]> workingBuffer_merge =
      std::make_unique<uint8_t[]>(m_lscWorkBufSize.out_merge_buf_size);
  LSC_LOG("workingBuffer_transform size(%d), workingBuffer_merge size(%d)",
          m_lscWorkBufSize.out_trans_work_buf_size,
          m_lscWorkBufSize.out_merge_buf_size);

  output.setConfig(rbaseTbl.getConfig());
  output.setBayer(src.getBayer());
  cfg.raw_wd = rbaseTbl.getConfig().i4ImgWd;
  cfg.raw_ht = rbaseTbl.getConfig().i4ImgHt;
  cfg.block_wd = rbaseTbl.getConfig().rCfgBlk.i4BlkW;  // half size
  cfg.block_ht = rbaseTbl.getConfig().rCfgBlk.i4BlkH;
  cfg.x_grid_num = rbaseTbl.getConfig().i4GridX;
  cfg.y_grid_num = rbaseTbl.getConfig().i4GridY;
  cfg.block_wd_last = rbaseTbl.getConfig().rCfgBlk.i4BlkLastW;
  cfg.block_ht_last = rbaseTbl.getConfig().rCfgBlk.i4BlkLastH;
  cfg.block_wd_first = rbaseTbl.getConfig().rCfgBlk.i4BlkFirstW;
  cfg.block_ht_first = rbaseTbl.getConfig().rCfgBlk.i4BlkFirstH;
  cfg.crop_ini_x = 0;
  cfg.crop_ini_y = 0;
  cfg.crop_end_x = rbaseTbl.getConfig().i4ImgWd;
  cfg.crop_end_y = rbaseTbl.getConfig().i4ImgHt;
  merge_tbl_data.working_buf_transform =
      reinterpret_cast<int*>(workingBuffer_transform.get());
  merge_tbl_data.working_buf_merge =
      reinterpret_cast<int*>(workingBuffer_merge.get());
  merge_tbl_data.hwtbl_use_RGBG = hwtbl_use_RGBG;
  merge_tbl_data.hwtbl_use_G = hwtbl_use_G;
  merge_tbl_data.hwtbl_merge = hwtbl_merge;

  LSC_RESULT ret = m_ShadingTrans.shading_merge_tbl(&merge_tbl_data);

  if (S_LSC_CONVERT_OK != ret) {
    LSC_ERR("transform failed, use original crop");
    output = rbaseTbl;
  }
  if (m_bdump) {
    char strFile[512] = {'\0'};
    LSC_SNPRINTF(strFile, 512,
                 "/data/vendor/camera_dump/shading_merge/"
                 "sensor_%d_shading_merge_tbl_GRGB.tbl",
                 m_i4SensorIdx);
    src.dump(strFile);
    LSC_SNPRINTF(strFile, 512,
                 "/data/vendor/camera_dump/shading_merge/"
                 "sensor_%d_shading_merge_tbl_G.tbl",
                 m_i4SensorIdx);
    rbaseTbl.dump(strFile);
    LSC_SNPRINTF(strFile, 512,
                 "/data/vendor/camera_dump/shading_merge/"
                 "sensor_%d_shading_merge_tbl_out.tbl",
                 m_i4SensorIdx);
    output.dump(strFile);
  }
  return true;
}
void LscMgrImp::changeThreadSetting() {
  pthread_setname_np(m_preCropThread.native_handle(), "PreCopThread");
  sched_param thread_param;
  int32_t policy;  //  for containing original policy;
  pthread_getschedparam(m_preCropThread.native_handle(), &policy,
                        &thread_param);
  thread_param.sched_priority = NICE_CAMERA_3A_MAIN;
  pthread_setschedparam(m_preCropThread.native_handle(), SCHED_OTHER,
                        &thread_param);
  //
  LSC_LOG(
      "sensor(%d), policy:(expect, result)=(%d, %d), "
      "priority:0x%08x",
      m_i4SensorIdx, policy, ::sched_getscheduler(0),
      thread_param.sched_priority);
}
void LscMgrImp::preCrop() {
  LSC_LOG("Thread id(%d)", ::gettid());
  uint32_t u4CapW = 0, u4CapH = 0;
  getRawSize((SENSOR_SCENARIO_ID_ENUM)m_eFullSensorMode, m_rSensorCropWin,
             m_u4NumSensorModes, u4CapW, u4CapH);
  uint32_t u4TgW = 0, u4TgH = 0;

  for (uint32_t j = 0; j < m_u4NumSensorModes; j++) {
    if (getRawSize((SENSOR_SCENARIO_ID_ENUM)j, m_rSensorCropWin,
                   m_u4NumSensorModes, u4TgW, u4TgH) &&
        (u4TgW != 0) && (u4TgH != 0)) {
      if (m_otp_16_9 && IS_16_9_SENSOR_MODE(j)) {
        LSC_LOG("Skip 16_9 sensor mode(%d)", j);
        continue;
      }
      LSC_LOG("Trfm(%d)[%dx%d -> %dx%d, crop(%d,%d,%d,%d)]", j, u4CapW, u4CapH,
              m_rTransformCfg[j].u4ResizeW, m_rTransformCfg[j].u4ResizeH,
              m_rTransformCfg[j].u4X, m_rTransformCfg[j].u4Y,
              m_rTransformCfg[j].u4W, m_rTransformCfg[j].u4H);
      shadingTrfmCore(m_pPreCrop->tbl[E_LSC_PRECROP_TBL][j],
                      m_preCropCapTbl[E_LSC_PRECROP_TBL], m_rTransformCfg[j]);
      shadingTrfmCore(m_pPreCrop->tbl[E_LSC_PRECROP_FLASHTBL][j],
                      m_preCropCapTbl[E_LSC_PRECROP_FLASHTBL],
                      m_rTransformCfg[j]);
      shadingTrfmCore(m_pPreCrop->tbl[E_LSC_PRECROP_GOLDENTBL][j],
                      m_preCropCapTbl[E_LSC_PRECROP_GOLDENTBL],
                      m_rTransformCfg[j]);
      if (m_eAlignFlag == E_LSC_ALIGN_MTK_OTP_ALIGN_OK) {
        shadingTrfmCore(m_pPreCrop->tbl[E_LSC_PRECROP_GUALIGNTBL][j],
                        m_preCropCapTbl[E_LSC_PRECROP_GUALIGNTBL],
                        m_rTransformCfg[j]);
      }
      if (m_bdump) {
        LSC_LOG("Dump pre_crop table");
        char strFile[512] = {'\0'};
        // aligned table
        LSC_SNPRINTF(
            strFile, 512,
            "/data/vendor/camera_dump/pre_crop/sensor_%d_precrop_out_%d.tbl",
            m_i4SensorIdx, j);
        m_pPreCrop->tbl[E_LSC_PRECROP_TBL][j].dump(strFile);
        // flash table
        LSC_SNPRINTF(strFile, 512,
                     "/data/vendor/camera_dump/pre_crop/"
                     "sensor_%d_precrop_flash_out_%d.tbl",
                     m_i4SensorIdx, j);
        m_pPreCrop->tbl[E_LSC_PRECROP_FLASHTBL][j].dump(strFile);
        // golden table
        LSC_SNPRINTF(strFile, 512,
                     "/data/vendor/camera_dump/pre_crop/"
                     "sensor_%d_precrop_golden_out_%d.tbl",
                     m_i4SensorIdx, j);
        m_pPreCrop->tbl[E_LSC_PRECROP_GOLDENTBL][j].dump(strFile);
        // GU aligned table
        LSC_SNPRINTF(strFile, 512,
                     "/data/vendor/camera_dump/pre_crop/"
                     "sensor_%d_precrop_gualign_out_%d.tbl",
                     m_i4SensorIdx, j);
        m_pPreCrop->tbl[E_LSC_PRECROP_GUALIGNTBL][j].dump(strFile);
      }
    } else {
      LSC_ERR("Error, invalid width and height, use default table");
      m_pPreCrop->tbl[E_LSC_PRECROP_TBL][j] =
          m_pCapLscTbl[E_LSC_HIGH_COLOR_TEMPERATURE];
      m_pPreCrop->tbl[E_LSC_PRECROP_FLASHTBL][j] = m_pCapLscTbl[E_LSC_FLASH];
      m_pPreCrop->tbl[E_LSC_PRECROP_GOLDENTBL][j] = m_GoldenHwTbl;
      if (m_eAlignFlag == E_LSC_ALIGN_MTK_OTP_ALIGN_OK) {
        m_pPreCrop->tbl[E_LSC_PRECROP_GUALIGNTBL][j] = m_GUAlignTbl;
      }
    }
  }
  m_pPreCrop->is_crop_done = true;
  LSC_LOG("pre-crop done");
}

void LscMgrImp::preCrop_16_9() {
  uint32_t u4CapW = 0, u4CapH = 0;
  getRawSize((SENSOR_SCENARIO_ID_ENUM)m_eFullSensorMode, m_rSensorCropWin,
             m_u4NumSensorModes, u4CapW, u4CapH);
  uint32_t u4TgW = 0, u4TgH = 0;

  for (uint32_t j = 0; j < m_u4NumSensorModes; j++) {
    // Only do preCrop in sensor mode of full-size 16:9
    if (!IS_16_9_SENSOR_MODE(j)) {
      continue;
    }
    if (getRawSize((SENSOR_SCENARIO_ID_ENUM)j, m_rSensorCropWin,
                   m_u4NumSensorModes, u4TgW, u4TgH) &&
        (u4TgW != 0) && (u4TgH != 0)) {
      LSC_LOG("Trfm(%d)[%dx%d -> %dx%d, crop(%d,%d,%d,%d)]", j, u4CapW, u4CapH,
              m_rTransformCfg[j].u4ResizeW, m_rTransformCfg[j].u4ResizeH,
              m_rTransformCfg[j].u4X, m_rTransformCfg[j].u4Y,
              m_rTransformCfg[j].u4W, m_rTransformCfg[j].u4H);
      shadingTrfmCore(m_pPreCrop->tbl[E_LSC_PRECROP_TBL][j],
                      m_preCropCapTbl[E_LSC_PRECROP_TBL], m_rTransformCfg[j]);
      shadingTrfmCore(m_pPreCrop->tbl[E_LSC_PRECROP_FLASHTBL][j],
                      m_preCropCapTbl[E_LSC_PRECROP_FLASHTBL],
                      m_rTransformCfg[j]);
      shadingTrfmCore(m_pPreCrop->tbl[E_LSC_PRECROP_GOLDENTBL][j],
                      m_preCropCapTbl[E_LSC_PRECROP_GOLDENTBL],
                      m_rTransformCfg[j]);
      if (m_eAlignFlag == E_LSC_ALIGN_MTK_OTP_ALIGN_OK) {
        shadingTrfmCore(m_pPreCrop->tbl[E_LSC_PRECROP_GUALIGNTBL][j],
                        m_preCropCapTbl[E_LSC_PRECROP_GUALIGNTBL],
                        m_rTransformCfg[j]);
      }
      if (m_bdump) {
        LSC_LOG("Dump pre_crop table");
        char strFile[512] = {'\0'};
        // aligned table
        LSC_SNPRINTF(
            strFile, 512,
            "/data/vendor/camera_dump/pre_crop/sensor_%d_precrop_out_%d.tbl",
            m_i4SensorIdx, j);
        m_pPreCrop->tbl[E_LSC_PRECROP_TBL][j].dump(strFile);
        // flash table
        LSC_SNPRINTF(strFile, 512,
                     "/data/vendor/camera_dump/pre_crop/"
                     "sensor_%d_precrop_flash_out_%d.tbl",
                     m_i4SensorIdx, j);
        m_pPreCrop->tbl[E_LSC_PRECROP_FLASHTBL][j].dump(strFile);
        // golden table
        LSC_SNPRINTF(strFile, 512,
                     "/data/vendor/camera_dump/pre_crop/"
                     "sensor_%d_precrop_golden_out_%d.tbl",
                     m_i4SensorIdx, j);
        m_pPreCrop->tbl[E_LSC_PRECROP_GOLDENTBL][j].dump(strFile);
        // GU aligned table
        LSC_SNPRINTF(strFile, 512,
                     "/data/vendor/camera_dump/pre_crop/"
                     "sensor_%d_precrop_gualign_out_%d.tbl",
                     m_i4SensorIdx, j);
        m_pPreCrop->tbl[E_LSC_PRECROP_GUALIGNTBL][j].dump(strFile);
      }
    } else {
      LSC_ERR("Error, invalid width and height, use default table");
      m_pPreCrop->tbl[E_LSC_PRECROP_TBL][j] =
          m_pCapLscTbl[E_LSC_HIGH_COLOR_TEMPERATURE];
      m_pPreCrop->tbl[E_LSC_PRECROP_FLASHTBL][j] = m_pCapLscTbl[E_LSC_FLASH];
      m_pPreCrop->tbl[E_LSC_PRECROP_GOLDENTBL][j] = m_GoldenHwTbl;
      if (m_eAlignFlag == E_LSC_ALIGN_MTK_OTP_ALIGN_OK) {
        m_pPreCrop->tbl[E_LSC_PRECROP_GUALIGNTBL][j] = m_GUAlignTbl;
      }
    }
  }
  m_pPreCrop->is_crop_done_16_9 = true;
  LSC_LOG("pre-crop done");
}
