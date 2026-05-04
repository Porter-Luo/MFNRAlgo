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
#ifndef AAA_LSC_MGR_LSC_MTK_LSCTUNINGPROVIDER_H_
#define AAA_LSC_MGR_LSC_MTK_LSCTUNINGPROVIDER_H_

#include <LscMgrCommonStruct.h>
#include <TuningDataProvider.h>
#include <ITuningDataProvider.h>
#include <camera_custom_lsc_nvram.h>
#include <memory>
#include <unordered_map>
#include <string>

class LscTuningProvider {
 public:
  LscTuningProvider(uint32_t sensorIdx, uint64_t user_id);
  ~LscTuningProvider() {}

  static LscTuningProvider* getInstance(uint32_t sensorIdx, uint64_t user_id);
  void updateTuningData(
      const NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rmapping_info);
  void updateTsfTuningData(
      const NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rmapping_info);

  NVRAM_CAMERA_SHADING_STRUCT* getShadingLut() { return &m_ShadingLut; }
  NVRAM_CAMERA_SHADING_ZOOM_LENS_MAPPING_STRUCT* getZoomLensPara() {
    return &m_ZoomLensPara;
  }
  NVRAM_CAMERA_SHADING_TSF_EXTEND_STRUCT* getTsfExtPara() {
    return &m_TsfExtPara;
  }
  int32_t* getTsfPara() { return m_TsfPara; }
  uint32_t* getTsfData() { return m_TsfData; }
  void setInitInfo(const LSC_INIT_INFO_T& initInfo);
  LscTuningProviderInitInfo_T* getInitInfo();
  string& getSensorName() { return m_sensor_name; }

 private:
  void controlTuningData();
  uint32_t m_sensorIdx;
  uint64_t m_user_id;
  string m_sensor_name;
  bool m_bLogEn;
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7 m_mappingInfo;
  NVRAM_CAMERA_SHADING_STRUCT m_ShadingLut;
  NVRAM_CAMERA_SHADING_ZOOM_LENS_MAPPING_STRUCT m_ZoomLensPara;
  NVRAM_CAMERA_SHADING_TSF_EXTEND_STRUCT m_TsfExtPara;
  int32_t m_TsfPara[1620];
  uint32_t m_TsfData[16000];
  inline static std::unordered_map<uint32_t, LscTuningProviderInitInfo_T>
      m_initInfo = {};
  int32_t m_dev_id = 0;
};
#endif  // AAA_LSC_MGR_LSC_MTK_LSCTUNINGPROVIDER_H_
