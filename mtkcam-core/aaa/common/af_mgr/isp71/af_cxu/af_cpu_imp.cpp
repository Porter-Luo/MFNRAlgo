/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2010. All rights reserved.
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

/********************************************************************************************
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
#define LOG_TAG "af_mgr"

#include <af_cxu/af_cpu_imp.h>

extern "C" {
#include <af_algo_if.h>
}
#include <af_param.h>

#include <stdio.h>
#include <string.h>

#include <array>
#include <memory>
#include <mutex>

template <typename T>
struct INST_T {
  std::once_flag onceFlag;
  std::unique_ptr<T> instance;
};

#define MGR_SENSOR_IDX_MAX 20
#define MY_INST INST_T<AfCPU>
static std::array<MY_INST, MGR_SENSOR_IDX_MAX> gMultiton;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
IAfCxU* AfCPU::getInstance(MINT32 sensorDev, MINT32 sensorIdx) {
  if (sensorIdx >= MGR_SENSOR_IDX_MAX || sensorIdx < 0) {
    // AFMGR_LOGE("[%s] Unsupport sensor Index: %d ; return idx 0 as default\n",
    //           __FUNCTION__, sensorIdx);
    sensorIdx = 0;
  }

  MY_INST& rSingleton = gMultiton[sensorIdx];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<AfCPU>(sensorIdx);
  });

  // AFMGR_LOGD("[%s] SensorDev(%d), SensorIdx(%d) instance(%p)\n",
  // __FUNCTION__, sensorDev, i4SensorIdx, rSingleton.instance.get());

  return rSingleton.instance.get();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32 AfCPU::init(MINT32 sensorDev,
                   MINT32 sensorIdx,
                   const AFUtilFuncPtr& func_ptr) {
  MINT32 err = 0;
  m_i4DgbLogLv = PROPERTY_GET("vendor.debug.af_mgr.enable", 0);
  m_i4DgbOneLineLv =
      PROPERTY_GET("vendor.debug.af_mgr.log.level", 0);  // af one-line log
  m_sensorIdx = sensorIdx;
  m_sensorDev = sensorDev;
  c_sensorAlgoID = (af_SensorDevEnum)m_sensorIdx;
  m_util_list = func_ptr;

  AFMGR_LOGD("%s mgr_test Dev=%d=sensorIdx=%d, real: %d %d\n", __FUNCTION__,
             m_sensorDev, m_sensorIdx, sensorDev, sensorIdx);

  // AFMGRTODO: cover no ISPCONFIG
  // for CPU config AF
  // ISP_AF_CONFIG_T::getInstance(m_sensorDev).resetParam();

  return err;
}

MINT32 AfCPU::config(ConfigAFInput_T& configInput,
                     ConfigAFOutput_T& configOutput) {
  AFMGR_LOGD("%s Dev(%d) +", __FUNCTION__, m_sensorDev);
  MINT32 err = 0;

  TGSize_W = configInput.initHWConfigData.tg_sz.width_size;
  TGSize_H = configInput.initHWConfigData.tg_sz.height_size;
  BINSize_W = configInput.initHWConfigData.bin_sz.width_size;
  BINSize_H = configInput.initHWConfigData.bin_sz.height_size;

  af_ParamUnit units[] = {
      {0, &(configInput.initHWConfigInput),
       sizeof(configInput.initHWConfigInput)},
      {1, &(configInput.initHWConfigData),
       sizeof(configInput.initHWConfigData)},
      {2, &(configOutput.initHWConfigOutput),
       sizeof(configOutput.initHWConfigOutput)},
  };
  af_ParamGroup group = {sizeof(units) / sizeof(*units), &units[0]};
  af_Process(c_sensorAlgoID, AF_INIT_HW_CONFIG_V2, &group, sizeof(group));

  AFMGR_LOGD("%s Dev(%d) -", __FUNCTION__, m_sensorDev);

  return err;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32 AfCPU::start(StartAFInput_T& input, StartAFOutput_T& output) {
  AFMGR_LOGD("%s Dev(%d) +", __FUNCTION__, m_sensorDev);
  MINT32 err = 0;

  // initAF
  af_ParamUnit units[] = {
      {0, &(input.initAlgoInput), sizeof(input.initAlgoInput)},
      {1, &(input.initAlgoCfg), sizeof(input.initAlgoCfg)},
      {2, &(input.initAlgoNvram), sizeof(input.initAlgoNvram)},
      {3, &(output.initAlgoOutput), sizeof(output.initAlgoOutput)},
  };
  af_ParamGroup group = {sizeof(units) / sizeof(*units), &units[0]};
  af_Process(c_sensorAlgoID, AF_INIT_V2, &group, sizeof(group));

  // lockAlgo if required
  doAlgoCommand(input.initAlgoCommand);

  AFMGR_LOGD("%s Dev(%d) -", __FUNCTION__, m_sensorDev);

  return err;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32 AfCPU::stop(af_LensInfo& LensInfo) {
  AFMGR_LOGD("%s ", __FUNCTION__);
  MINT32 err = 0;

  //  getLensInfo(LensInfo);  // To get lensInfo before stop preview

  // m_pMcuDrv = NULL;
  return err;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32 AfCPU::uninit() {
  AFMGR_LOGD("%s ", __FUNCTION__);
  MINT32 err = 0;

  return err;
}

MINT32 AfCPU::doAF(DoAFInput_T& doAfInput,
                   DoAFOutput_T& doAfOutput,
                   const void* afoBuf) {
  MINT32 err = 0;

  // if (!m_pMcuDrv) {
  //    err = 1;
  //    AFMGR_LOGE("%s m_pMcuDrv NULL", __FUNCTION__);
  //}

  // doAlgoCommand
  if (!err) {
    AlgoCommand_T& newCommand = doAfInput.algoCommand;
    doAlgoCommand(newCommand);
  }

  if (!err) {
    if (doAfInput.algoCommand.isSkipAf == 0) {
      // get LensInfo ; move to outer doAF, from 3AHal set lens info

      // get time
      struct timeval cur_time = {0};
      gettimeofday(&cur_time, NULL);
      doAfInput.afInput.current_time.tv_sec = cur_time.tv_sec;
      doAfInput.afInput.current_time.tv_usec = cur_time.tv_usec;

      // afo info
      MINT32 afoBlkSzByte =
          doAfInput.afInput.stat_profile.afo_blk_sz_byte;  // bytes/block
      MINT32 bankSize = doAfInput.afInput.stat_profile.num_blk_x *
                        afoBlkSzByte;  // bytes/bank = bytes/block * block/bank
      MUINT32 afoStride = doAfInput.afInput.stat_profile.num_stride;  // blocks
      AFMGR_LOGD_IF(LEVEL_VERBOSE,
                    "%s: afoBlkSzByte %d, bankSize %d, afoStride %d",
                    __FUNCTION__, afoBlkSzByte, bankSize, afoStride);
      AFMGR_LOGD_IF((doAfOutput.afHandleCfg.afo_blk_sz_byte !=
                     doAfInput.afInput.stat_profile.afo_blk_sz_byte),
                    "%s: Error! blkszByte mismatch, out %d in %d\n",
                    __FUNCTION__, doAfOutput.afHandleCfg.afo_blk_sz_byte,
                    doAfInput.afInput.stat_profile.afo_blk_sz_byte);

      // 1. algo setup afo
      af_ParamUnit units[] = {
          {0, &doAfInput.afSetupAfoInput, sizeof(doAfInput.afSetupAfoInput)},
          {1, const_cast<void*>(reinterpret_cast<const void*>(afoBuf)),
           sizeof(afoBuf)},
          {2, &(doAfInput.afPdInfo), sizeof(doAfInput.afPdInfo)},
          {3, &(doAfInput.afAiInfo), sizeof(doAfInput.afAiInfo)},
          {4, &(doAfInput.afMdInfo), sizeof(doAfInput.afMdInfo)},
          // {5 , &(doAfInput.ot_map_addr), doAfInput.afInput.ot_map_size},
      };
      af_ParamGroup group = {sizeof(units) / sizeof(*units), &units[0]};
      af_Process(c_sensorAlgoID, AF_SETUP_AFO_V2, &group, sizeof(group));

      // 2. algo handle
      af_ParamUnit unitsHandle[] = {
          {0, &(doAfInput.afInput), sizeof(doAfInput.afInput)},
          {1, &(doAfOutput.afOutput), sizeof(doAfOutput.afOutput)},
          {2, &(doAfOutput.afHandleCfg), sizeof(doAfOutput.afHandleCfg)},
          {3, doAfInput.awb_buf_addr, doAfInput.afInput.awb_buf_size},
          {4, &(doAfOutput.afDebugOutput), sizeof(doAfOutput.afDebugOutput)},
          {5, &(doAfInput.aiSeg), sizeof(doAfInput.aiSeg)},
      };
      af_ParamGroup groupHandle = {sizeof(unitsHandle) / sizeof(*unitsHandle),
                                   &unitsHandle[0]};
      af_Process(c_sensorAlgoID, AF_HANDLE_V2, &groupHandle,
                 sizeof(groupHandle));
    } else {
      // clear is_config_changed since it's not udpated by calling AF_HANDLE
      doAfOutput.afHandleCfg.is_config_changed = 0;
    }
    AFMGR_LOGD_IF((doAfInput.algoCommand.isSkipAf | LEVEL_FLOW),
                  "%s Dev(%d) : algoHandleAF(%d), get r_cfgNum(%d) set "
                  "w_cfgNum(%d), changed(%d)",
                  __FUNCTION__, m_sensorDev, (!doAfInput.algoCommand.isSkipAf),
                  doAfInput.afInput.stat_profile.config_num,
                  doAfOutput.afHandleCfg.config_num,
                  doAfOutput.afHandleCfg.is_config_changed);

    // MoveLens
    m_u8MvLensTS = MoveLensTo(doAfOutput.afOutput.af_pos);
    doAfOutput.mvLensTS = m_u8MvLensTS;
  }

  return err;
}
MINT32 AfCPU::updateNVRAM(StartAFInput_T& input, StartAFOutput_T& output) {
  AFMGR_LOGD("%s Dev(%d) +", __FUNCTION__, m_sensorDev);
  MINT32 err = 0;

  af_ParamUnit units[] = {
      {0, &(input.initAlgoInput), sizeof(input.initAlgoInput)},
      {1, &(input.initAlgoCfg), sizeof(input.initAlgoCfg)},
      {2, &(input.initAlgoNvram), sizeof(input.initAlgoNvram)},
      {3, &(output.initAlgoOutput), sizeof(output.initAlgoOutput)},
  };
  af_ParamGroup group = {sizeof(units) / sizeof(*units), &units[0]};
  af_Process(c_sensorAlgoID, AF_INIT_V2, &group, sizeof(group));

  // cancel algo if required
  doAlgoCommand(input.initAlgoCommand);

  AFMGR_LOGD("%s Dev(%d) -", __FUNCTION__, m_sensorDev);

  return err;
}
// DB-flow
int32_t AfCPU::updateTuningInfo(AFTuningInfo_T& inTuningInfo,
                                AFTuningSet_T* outTuningSet) {
  int32_t err = 0;

  if (1) {
    AFMGR_LOGD(
        "[%s] Dev(%d), sensorDrvId(0x%x) sensorMode(%d)"
        "action(%d) project(%d) custom_00(%d) app(%d) module(%d)",
        __FUNCTION__, m_sensorDev, inTuningInfo.sensorDrvId,
        inTuningInfo.sensorMode, inTuningInfo.action, inTuningInfo.project,
        inTuningInfo.custom_00, inTuningInfo.app, inTuningInfo.cam_module);

    // update parameter key
    af_ParamMapKey paramMapKey = {0};
    paramMapKey.db_CustomIDAF = inTuningInfo.custom_00;
    paramMapKey.db_ProjectIDAF = inTuningInfo.project;
    paramMapKey.db_SensorIDAF = inTuningInfo.sensorDrvId;
    paramMapKey.db_ActionIDAF = inTuningInfo.action;
    paramMapKey.db_SensorModeIDAF = inTuningInfo.sensorMode;
    paramMapKey.db_AppIDAF = inTuningInfo.app;
    paramMapKey.db_CameraModuleIDAF = inTuningInfo.cam_module;
    af_Process(c_sensorAlgoID, AF_SET_PARAM_MAP_KEY_ORG, &paramMapKey,
               sizeof(paramMapKey));

    // load parameters from algo DB
    // clear tuning set before load from algo again
    memset(outTuningSet, 0, sizeof(AFTuningSet_T));
    outTuningSet->easytuning.type = AF_TUNING_PARAM_EASYTUNING;
    outTuningSet->common.type = AF_TUNING_PARAM_COMMON;
    outTuningSet->calitable.type = AF_TUNING_PARAM_CALITABLE;
    outTuningSet->hybrid_coefs1.type = AF_TUNING_PARAM_HB;
    outTuningSet->temp_err.type = AF_TUNING_PARAM_TEMPERR;
    outTuningSet->zo_effect.type = AF_TUNING_PARAM_ZE;
    outTuningSet->dual_af_coefs1.type = AF_TUNING_PARAM_DUAL;
    outTuningSet->pdaf_coefs.type = AF_TUNING_PARAM_PD;
    af_ParamUnit unitsTuningParam[] = {
        {0, &(outTuningSet->easytuning), sizeof(outTuningSet->easytuning)},
        {1, &(outTuningSet->common), sizeof(outTuningSet->common)},
        {2, &(outTuningSet->calitable), sizeof(outTuningSet->calitable)},
        {3, &(outTuningSet->hybrid_coefs1),
         sizeof(outTuningSet->hybrid_coefs1)},
        {4, &(outTuningSet->temp_err), sizeof(outTuningSet->temp_err)},
        {5, &(outTuningSet->zo_effect), sizeof(outTuningSet->zo_effect)},
        {6, &(outTuningSet->dual_af_coefs1),
         sizeof(outTuningSet->dual_af_coefs1)},
        {7, &(outTuningSet->pdaf_coefs), sizeof(outTuningSet->pdaf_coefs)},
        //...
    };
    af_ParamGroup groupTuningParam = {
        sizeof(unitsTuningParam) / sizeof(*unitsTuningParam),
        &unitsTuningParam[0]};
    af_Process(c_sensorAlgoID, AF_GET_TUNING_PARAM, &groupTuningParam,
               sizeof(groupTuningParam));

    // check result
    if ((NULL == outTuningSet->easytuning.data) ||
        (NULL == outTuningSet->common.data) ||
        (NULL == outTuningSet->calitable.data) ||
        (NULL == outTuningSet->hybrid_coefs1.data) ||
        (NULL == outTuningSet->temp_err.data) ||
        (NULL == outTuningSet->zo_effect.data) ||
        (NULL == outTuningSet->dual_af_coefs1.data) ||
        (NULL == outTuningSet->pdaf_coefs.data)) {
      outTuningSet->isValid = false;
    } else {
      outTuningSet->isValid = true;
    }
    AFMGR_LOGD("[%s] isValid %d, ptr %p %p %p %p %p %p %p %p\n", __FUNCTION__,
               outTuningSet->isValid, outTuningSet->easytuning.data,
               outTuningSet->common.data, outTuningSet->calitable.data,
               outTuningSet->hybrid_coefs1.data, outTuningSet->temp_err.data,
               outTuningSet->zo_effect.data, outTuningSet->dual_af_coefs1.data,
               outTuningSet->pdaf_coefs.data);

// check log
#if 0
    for (int t = 0 ; t < AF_TUNING_PARAM_NUM ; t++) {
      af_TuningParam *tmp;
      if (t == AF_TUNING_PARAM_EASYTUNING) {
        tmp = &(outTuningSet->easytuning);
      } else if (t == AF_TUNING_PARAM_COMMON) {
        tmp = &(outTuningSet->common);
      } else {
        continue;
      }
      AFMGR_LOGD("Type[%d] size %d: ", tmp->type, tmp->size);
      for (int i = 0 ; i+2 < tmp->size ; i+=3) {
        AFMGR_LOGD_IF(LEVEL_VERBOSE, "[%d]%d [%d]%d [%d]%d ",
                        i, tmp->data[i], i+1, tmp->data[i+1],
                        i+2, tmp->data[i+2]);
      }
    }
#endif
  }

  err = outTuningSet->isValid;

  return err;
}
MINT32 AfCPU::getDebugInfo(AF_DEBUG_INFO_T& rAFDebugInfo) {
  AFMGR_LOGD_IF(LEVEL_FLOW, "%s ", __FUNCTION__);
  MINT32 err = 0;

  af_ParamUnit units[] = {
      {0, &rAFDebugInfo, sizeof(rAFDebugInfo)},
  };
  af_ParamGroup group = {sizeof(units) / sizeof(*units), &units[0]};
  af_Process(c_sensorAlgoID, AF_GET_DGB_INFO, &group, sizeof(group));

  return err;
}
MINT32 AfCPU::getPdBlocks(af_GetPdBlockInputV2 pdBlockInput,
                          af_GetPdBlockOutputV2& pdBlockOutput) {
  AFMGR_LOGD_IF(LEVEL_FLOW, "%s ", __FUNCTION__);

  MINT32 err = 0;

  af_ParamUnit units[] = {
      {0, &(pdBlockInput), sizeof(pdBlockInput)},
      {1, &(pdBlockOutput), sizeof(pdBlockOutput)},
  };
  af_ParamGroup group = {sizeof(units) / sizeof(*units), &units[0]};
  af_Process(c_sensorAlgoID, AF_GET_PD_BLOCKS_V2, &group, sizeof(group));

  return err;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32 AfCPU::resume() {
  AFMGR_LOGD("%s ", __FUNCTION__);
  MINT32 err = 0;
  return err;
}
MINT32 AfCPU::suspend() {
  AFMGR_LOGD("%s ", __FUNCTION__);
  MINT32 err = 0;
  return err;
}
MINT32 AfCPU::abort() {
  AFMGR_LOGD("%s ", __FUNCTION__);
  MINT32 err = 0;
  return err;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32 AfCPU::doAlgoCommand(AlgoCommand_T newCommand) {
  MINT32 err = 0;

  // update requestNum first
  m_sCommand.requestNum = newCommand.requestNum;
  // print log if AlgoCommand change
  if (memcmp(&newCommand, &m_sCommand, sizeof(AlgoCommand_T)) != 0 ||
      LEVEL_FLOW) {
    AFMGR_LOGD(
        "doAlgoCommand: requestNum = %4d, afLibMode = %2d, mfPos = %4d, "
        "eLockAlgo = %1d, bTrigger = %1d, bCancel = %1d, bTargetAssistMove = "
        "%1d, isSkipAf = %1d / ",
        newCommand.requestNum, newCommand.afLibMode, newCommand.mfPos,
        newCommand.eLockAlgo, newCommand.bTrigger, newCommand.bCancel,
        newCommand.bTargetAssistMove, newCommand.isSkipAf);
  }
  // doAlgoCommand
  // CxUFlow_doAlgoCommand();
  AlgoCommand_T& in = newCommand;
  AlgoCommand_T* out = &m_sCommand;

  // 1. To update requestNum
  out->requestNum = in.requestNum;

  // 2. To update LibMode
  if (out->afLibMode != in.afLibMode) {
    out->afLibMode = in.afLibMode;
    if (out->afLibMode >= AF_ALGO_MODE_MIN &&
        out->afLibMode <= AF_ALGO_MODE_MAX) {
      // afc_setAFMode(Dev, &(out->afLibMode));
      af_ParamUnit units[] = {
          {0, &out->afLibMode, sizeof(out->afLibMode)},
      };
      af_ParamGroup group = {sizeof(units) / sizeof(*units), &units[0]};
      af_Process(c_sensorAlgoID, AF_SET_MODE, &group, sizeof(group));
    }

    // reset mfpos when MF mode in
    if (in.afLibMode == AF_ALGO_MODE_MF)
      out->mfPos = -1;
  }

  // 3. To update MFPos
  if (out->mfPos != in.mfPos) {
    out->mfPos = in.mfPos;
    if (in.afLibMode == AF_ALGO_MODE_MF && out->mfPos >= 0) {
      // afc_setMFPos(Dev, out->mfPos);
      af_ParamUnit units[] = {
          {0, &out->mfPos, sizeof(out->mfPos)},
      };
      af_ParamGroup group = {sizeof(units) / sizeof(*units), &units[0]};
      af_Process(c_sensorAlgoID, AF_SET_MF_POS, &group, sizeof(group));
      af_Process(c_sensorAlgoID, AF_TRIGGER, 0, 0);

      // afc_trigger(Dev);
    }
  }

  // 4. targetAssistMove
  if (out->bTargetAssistMove != in.bTargetAssistMove) {
    out->bTargetAssistMove = in.bTargetAssistMove;
    if (in.bTargetAssistMove == 1) {
      // afc_targetAssistMove(Dev);
      af_Process(c_sensorAlgoID, AF_TARGET_ASSIST_MOVE, 0, 0);
    }
  }

  // 5. lockAlgo or unlockAlgo
  if (out->eLockAlgo != in.eLockAlgo) {
    out->eLockAlgo = in.eLockAlgo;
    if (out->eLockAlgo == AfCommand_Start) {
      // afc_cancel(Dev);
      af_Process(c_sensorAlgoID, AF_CANCEL, 0, 0);
      // afc_lock(Dev);
      af_Process(c_sensorAlgoID, AF_LOCK, 0, 0);
    } else if (out->eLockAlgo == AfCommand_Cancel) {
      // afc_unlock(Dev);
      af_Process(c_sensorAlgoID, AF_UNLOCK, 0, 0);
    }
  }

  // 6. TriggerAlgo or CancelAlgo
  if ((out->bCancel != in.bCancel) && (out->bTrigger != in.bTrigger)) {
    // Cancel + Trigger at the same frame ==> Cancel followed by Trigger
    out->bCancel = in.bCancel;
    if (out->bCancel) {
      // afc_cancel(Dev);
      af_Process(c_sensorAlgoID, AF_CANCEL, 0, 0);
    }
    out->bTrigger = in.bTrigger;
    if (out->bTrigger) {
      // afc_trigger(Dev);
      af_Process(c_sensorAlgoID, AF_TRIGGER, 0, 0);
    }
  } else if (out->bTrigger != in.bTrigger) {
    out->bTrigger = in.bTrigger;
    if (out->bTrigger) {
      // afc_trigger(Dev);
      af_Process(c_sensorAlgoID, AF_TRIGGER, 0, 0);
    }
  } else if (out->bCancel != in.bCancel) {
    out->bCancel = in.bCancel;
    if (out->bCancel) {
      // afc_cancel(Dev);
      af_Process(c_sensorAlgoID, AF_CANCEL, 0, 0);
    }
  }

  return err;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MUINT64 AfCPU::getTimeStamp_us() {
  struct timespec t;
  t.tv_sec = t.tv_nsec = 0;
  clock_gettime(CLOCK_MONOTONIC, &t);

  MINT64 timestamp = ((t.tv_sec) * 1000000000LL + t.tv_nsec) / 1000;
  return timestamp;  // from nano to us
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MUINT64 AfCPU::MoveLensTo(MINT32 targetPos) {
  // AFMGR_LOGD("#(%5d) fake-%s Dev(%d) DAC(%d)", m_sCommand.requestNum,
  //           __FUNCTION__, m_sensorDev, targetPos);
  return 0;
  /*
      MUINT64 TS_BeforeMoveMCU = 0; // timestamp of before moveMCU
      MUINT64 TS_AfterMoveMCU = 0;  // timestamp of after moveMCU

      // adb control lens directly
      motorDisable    =
     NSCam::Utils::Properties::property_get_int32("vendor.debug.af_motor.disable",
     0); if(motorDisable)
      {
          motorMFPos      =
     NSCam::Utils::Properties::property_get_int32("vendor.debug.af_motor.position",
     0);
      }

      if ( m_pMcuDrv)
      {
          if ( motorDisable == 1)
          {
              if ( motorMFPos < 1024 && motorMFPos != motorMFPosPre)
              {
                  motorMFPosPre = motorMFPos;
                  m_pMcuDrv->moveMCU( motorMFPos);
              }
          }
          else if ( (targetPosPre != targetPos) || (m_sCommand.requestNum <= 3)
     )
          {
              AFMGR_LOGD("#(%5d) %s Dev(%d) DAC(%d)", m_sCommand.requestNum,
     __FUNCTION__, m_sensorDev, targetPos); TS_BeforeMoveMCU =
     getTimeStamp_us(); if (m_pMcuDrv->moveMCU( targetPos))
              {
                  targetPosPre = targetPos;
              }
              TS_AfterMoveMCU = getTimeStamp_us();
          }
      }
      else
      {
          AFMGR_LOGE( "%s Fail, Dev %d", __FUNCTION__, m_sensorDev);
      }

      if (TS_BeforeMoveMCU != 0)
      {
          // update time stamp of moveMCU
          return (MUINT64)((TS_BeforeMoveMCU + TS_AfterMoveMCU) / 2);
      }
      else
      {
          // inherit the original one
          return m_u8MvLensTS;
      }
  */
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32 AfCPU::getLensInfo(af_LensInfo& a_rLensInfo) {
  return 0;
  /*
      MRESULT ret = E_3A_ERR;
      mcuMotorInfo rMotorInfo;

      if ( m_pMcuDrv)
      {
          ret = m_pMcuDrv->getMCUInfo(&rMotorInfo);

          if ( a_rLensInfo.current_pos != (MINT32)rMotorInfo.u4CurrentPosition)
          {
              AFMGR_LOGD_IF( LEVEL_VERBOSE,
                           "%s Dev %d, curPos %d, ",
                           __FUNCTION__,
                           m_sensorDev,
                           (MINT32)rMotorInfo.u4CurrentPosition);
          }

          a_rLensInfo.current_pos   = (MINT32)rMotorInfo.u4CurrentPosition;
          a_rLensInfo.is_motor_open   =         rMotorInfo.bIsMotorOpen;
          a_rLensInfo.is_motor_moving =         rMotorInfo.bIsMotorMoving;
          a_rLensInfo.inf_pos       = (MINT32)rMotorInfo.u4InfPosition;
          a_rLensInfo.macro_pos     = (MINT32)rMotorInfo.u4MacroPosition;
          a_rLensInfo.is_support_sr   =         rMotorInfo.bIsSupportSR;

          AFMGR_LOGD_IF( LEVEL_VERBOSE,
                       "%s Dev %d, %d, %d, %d, %d, %d, %d",
                       __FUNCTION__,
                       m_sensorDev,
                       a_rLensInfo.current_pos,
                       a_rLensInfo.is_motor_open,
                       a_rLensInfo.is_motor_moving,
                       a_rLensInfo.inf_pos,
                       a_rLensInfo.macro_pos,
                       a_rLensInfo.is_support_sr);

          ret = S_AF_OK;
      }
      else
      {
          AFMGR_LOGD_IF( LEVEL_FLOW,
                       "%s Fail, Dev %d",
                       __FUNCTION__,
                       m_sensorDev);
      }
      return ret;
  */
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32 AfCPU::SyncAF_setSyncMode(MINT32 syncMode) {
  MINT32 err = 0;
  af_ParamUnit units[] = {
      {0, &syncMode, sizeof(syncMode)},
  };
  af_ParamGroup group = {sizeof(units) / sizeof(*units), &units[0]};
  af_Process(c_sensorAlgoID, AF_SYNC_SET_MODE, &group, sizeof(group));

  return err;
}
MINT32 AfCPU::SyncAF_motorRange(af_SyncInfo& sCamInfo) {
  MINT32 err = 0;
  af_ParamUnit units[] = {
      {0, &sCamInfo, sizeof(sCamInfo)},
  };
  af_ParamGroup group = {sizeof(units) / sizeof(*units), &units[0]};
  af_Process(c_sensorAlgoID, AF_SYNC_MOTOR_RANGE, &group, sizeof(group));

  return err;
}
MINT32 AfCPU::SyncAF_getSyncInfo(af_SyncInfo& sCamInfo) {
  MINT32 ret = 0;
  af_ParamUnit units[] = {
      {0, &sCamInfo, sizeof(sCamInfo)},
      {1, &ret, sizeof(ret)},
  };
  af_ParamGroup group = {sizeof(units) / sizeof(*units), &units[0]};
  af_Process(c_sensorAlgoID, AF_SYNC_GET_INFO, &group, sizeof(group));
  ret = *(reinterpret_cast<int*>(group.units[1].data));

  return ret;
}
MINT32 AfCPU::SyncAF_setSyncInfo(MINT32 pos, af_SyncInfo& sCamInfo) {
  MINT32 err = 0;
  af_ParamUnit units[] = {
      {0, &sCamInfo, sizeof(sCamInfo)},
      {1, &pos, sizeof(pos)},
  };
  af_ParamGroup group = {sizeof(units) / sizeof(*units), &units[0]};
  af_Process(c_sensorAlgoID, AF_SYNC_SET_INFO, &group, sizeof(group));
  AFMGR_LOGD("SyncAF_setSyncInfo DAC(%d)", pos);

  return err;
}
MINT32 AfCPU::SyncAF_getMain2CalibPos(af_SyncInfo& sCamInfo) {
  MINT32 err = 0;
  af_ParamUnit units[] = {
      {0, &sCamInfo, sizeof(sCamInfo)},
  };
  af_ParamGroup group = {sizeof(units) / sizeof(*units), &units[0]};
  af_Process(c_sensorAlgoID, AF_SYNC_GET_MAIN2_CALIB_POS, &group,
             sizeof(group));

  return err;
}
MINT32 AfCPU::SyncAF_calibPos(af_SyncInfo& sCamInfo) {
  MINT32 err = 0;
  af_ParamUnit units[] = {
      {0, &sCamInfo, sizeof(sCamInfo)},
  };
  af_ParamGroup group = {sizeof(units) / sizeof(*units), &units[0]};
  af_Process(c_sensorAlgoID, AF_SYNC_CALIB_AF_POS, &group, sizeof(group));

  return err;
}
MUINT64 AfCPU::SyncAF_moveLensSyncAF(MINT32 targetPos) {
  MINT32 err = 0;
  MoveLensTo(targetPos);
  return err;
}

MINT32 AfCPU::updateAFOTPInfo(af_OtpInfo& S2aAF_t) {
  MINT32 ret = 0;
  af_ParamUnit units[] = {
      {0, &S2aAF_t, sizeof(S2aAF_t)},
  };
  af_ParamGroup group = {sizeof(units) / sizeof(*units), &units[0]};
  af_Process(c_sensorAlgoID, AF_OTP_READ_DATA, &group, sizeof(group));
  return ret;
}
