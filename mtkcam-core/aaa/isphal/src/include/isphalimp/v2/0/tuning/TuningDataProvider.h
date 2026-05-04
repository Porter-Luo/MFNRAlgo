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
/* MediaTek Inc. (C) 2020. All rights reserved.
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
 * ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 * PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 * ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 * PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */
#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V2_0_TUNING_TUNINGDATAPROVIDER_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V2_0_TUNING_TUNINGDATAPROVIDER_H_

// mtk / isphal
#include <ITuningDataProvider.h>
#include <ispblocks/IspBlockControls.h>
#include <tuning/TuningDataProvider_def.h>
#include <fw_tripod_detection/fw_tripod_detect.h>
#include <tuning/ParameterHistoryHandler.h>

// mtkcam
#include <mtkcam-core/utils/mapping_mgr/cam_idx_mgr.h>

// custom
#include <DBAccessor/auto/isp/isp_db_DBHandle.h>
#include <camera_custom_isp_nvram.h>
#include <ispif_fw_db.h>

// libcamera_ext
#include <BasicModule/debug/debug_CameraDebugType.h>

// stl
#include <memory>  // std::shared_ptr
#include <thread>  // std::thread
#include <type_traits>

#include <string>
#include <vector>
#include "BasicModule/auto/isp/isp_db_Type.h"
#include "isp_interpInfo_db.h"

#define DB_TUNING_CACHE_NUM (100)

namespace mtk {
namespace isphal {
namespace v1_0 {


// Isp grouping type
struct IspGroupType_ACTS : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef void* DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_AKS : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_aks_Param DBType;
  typedef AKS_interpInfo_T InterpInfoType;
};
struct IspGroupType_BPC : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_bpcbpc_Param DBType;
  typedef BPC_BPC_interpInfo_T InterpInfoType;
};
struct IspGroupType_CT : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_bpcct_Param DBType;
  typedef BPC_CT_interpInfo_T InterpInfoType;
};
struct IspGroupType_PDC : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_bpcpdc_Param DBType;
  typedef BPC_PDC_interpInfo_T InterpInfoType;
};
struct IspGroupType_C2G : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef void* DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_CAC : v1::ITuningDataProvider::IspGroupTypeBase {
#if SUPPORT_CAC == 1
  typedef isp_cac_Param DBType;
#else
  typedef void* DBType;
#endif
  typedef void* InterpInfoType;
};
struct IspGroupType_CCM : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef ccm_matrix_t MatrixType;  // 9(CCM_MATRIX_NUM) elements
  typedef void* DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_CNR : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_cnrcnr_Param DBType;
  typedef CNR_CNR_interpInfo_T InterpInfoType;
};
struct IspGroupType_CCR : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_cnrccr_Param DBType;
  typedef CNR_CCR_interpInfo_T InterpInfoType;
};
struct IspGroupType_ABF : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_cnrabf_Param DBType;
  typedef CNR_ABF_interpInfo_T InterpInfoType;
};
struct IspGroupType_DGN : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef void* DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_DM : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_dm_Param DBType;
  typedef DM_interpInfo_T InterpInfoType;
};
struct IspGroupType_DRZH2N : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_swdrzh2n_Param DBType;
  typedef SW_DRZH2N_interpInfo_T InterpInfoType;
};
struct IspGroupType_DRZS4N : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_drzs4n_Param DBType;
  typedef DRZS4N_interpInfo_T InterpInfoType;
};
struct IspGroupType_DRZS8T : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_drzs8t_Param DBType;
  typedef DRZS8T_interpInfo_T InterpInfoType;
};
struct IspGroupType_EE : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_ee_Param DBType;
  typedef EE_interpInfo_T InterpInfoType;
};
struct IspGroupType_FRZ : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_frz_Param DBType;
  typedef FRZ_interpInfo_T InterpInfoType;
};
struct IspGroupType_FUS : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_fwfus_Param DBType;
  typedef isp_fwfusnr_Param NR_DBType;
  typedef isp_fwfusnm_Param NM_DBType;
  typedef isp_fwfuscfg_Param CFG_DBType;
  typedef isp_swvhdr_Param SWHDR_DBType;
  typedef FW_FUS_interpInfo_T InterpInfoType;
};

struct IspGroupType_G2C : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef void* DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_G2CX : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef void* DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_GGM : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef void* DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_HLR : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef void* DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_HPX : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef void* DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_IGGM : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef void* DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_LSC : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_fwra_Param DBType;
  typedef FW_RA_interpInfo_T InterpInfoType;
};
struct IspGroupType_LSC_ISOBASE : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_fwra_Param DBType;
  typedef FW_RA_interpInfo_T InterpInfoType;
};
struct IspGroupType_LSC_CONFIG : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_lscconfig_Param DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_LSC_ENRESERVE : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_lscen_Param DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_LSC_PARARESERVE
    : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_lscpara_Param DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_LSC_CAPTBL0 : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_lsccapct0tbl_Param DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_LSC_CAPTBL1 : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_lsccapct1tbl_Param DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_LSC_CAPTBL2 : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_lsccapct2tbl_Param DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_LSC_CAPTBL3 : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_lsccapct3tbl_Param DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_LSC_OTPTBL : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_lscotptbl_Param DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_LSC_OTPCONFIG : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_lscotpconfig_Param DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_LSC_ZOOMPARA : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_lsczoom_Param DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_LSC_ZOOMTBL : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_lsczoomtbl_Param DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_LSC_TSFEXTBL : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_tsfparaextbl_Param DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_TSF_DATA : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_tsfdatatbl_Param DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_TSF_PARA : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_tsfparatbl_Param DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_LTM : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef void* DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_LTMS : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef void* DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_NDG : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef void* DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_OBC : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_obcgray_Param DBType;
  typedef OBC_GRAY_interpInfo_T InterpInfoType;
};
struct IspGroupType_OBC_OFST : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_obcofst_Param DBType;
  typedef OBC_OFST_interpInfo_T InterpInfoType;
};
struct IspGroupType_OMC : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef void* DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_QBPC : v1::ITuningDataProvider::IspGroupTypeBase {
#if SUPPORT_QuadBayer == 1
  typedef isp_qbpc_Param DBType;
  typedef QBPC_interpInfo_T InterpInfoType;
#else
  typedef void* DBType;
  typedef void* InterpInfoType;
#endif
};
struct IspGroupType_QRM : v1::ITuningDataProvider::IspGroupTypeBase {
#if SUPPORT_QuadBayer == 1
  typedef isp_qrm_Param DBType;
  typedef QRM_interpInfo_T InterpInfoType;
#else
  typedef void* DBType;
  typedef void* InterpInfoType;
#endif
};
struct IspGroupType_REC : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_rec_Param DBType;
  typedef REC_interpInfo_T InterpInfoType;
};
struct IspGroupType_RZH1N2T : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef void* DBType;
  typedef void* InterpInfoType;
};
#ifdef ISP_HAL_MT8195
struct IspGroupType_RZH4N6T : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_rzh4n6t_Param DBType;
  typedef RZH4N6T_interpInfo_T InterpInfoType;
};
#endif
struct IspGroupType_SNR : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_snr_Param DBType;
  typedef SNR_interpInfo_T InterpInfoType;
};

struct IspGroupType_SNR_SKIN_LINK : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef void* NvramType;
  typedef isp_fwsnr_Param DBType;
};

struct IspGroupType_SNR_TBL : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_snrtbl_Param DBType;
  typedef void* InterpInfoType;
};

struct IspGroupType_SNR_TNR : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef void* DBType;
  typedef void* InterpInfoType;
};

struct IspGroupType_SNRS : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_snrs_Param DBType;
  typedef SNRS_interpInfo_T InterpInfoType;
};

struct IspGroupType_SNRS_TBL : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_snrstbl_Param DBType;
  typedef void* InterpInfoType;
};

struct IspGroupType_TCY : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_fwmetcy_Param DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_TDSHP : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_tdshp_Param DBType;
  typedef TDSHP_interpInfo_T InterpInfoType;
};
struct IspGroupType_HFG : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_tdshphfg_Param DBType;
  typedef TDSHP_HFG_interpInfo_T InterpInfoType;
};

#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
struct IspGroupType_TCC : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_tcc_Param DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_URZ6T : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_urz6t_Param DBType;
  typedef URZ6T_interpInfo_T InterpInfoType;
};
struct IspGroupType_DRZ8T : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_drz8t_Param DBType;
  typedef DRZ8T_interpInfo_T InterpInfoType;
};
struct IspGroupType_WPE : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_wpet_Param DBType;
  typedef void* InterpInfoType;
};

#endif

/*
typedef struct {
  isp_fdcolor_Param* FD_COLOR;            // FD color param
  isp_c3dlut_Param* C3D_TBL;              // HW C3D table
  isp_color_Param* COLOR_TBL;             // HW color param
  isp_fwcolor_Param* FW_COLOR_ENG;        // FW color enginge param
  isp_fwcolorsat_Param* FW_COLORSAT_ENG;  // FW color_sat enginge param
  isp_fwlmc_Param* FW_LMC_ENG;            // FW LMC engine param
} ISP_DB_COLOR_STRUCT;  } ISP_NVRAM_CCM;
*/
struct IspGroupType_TNC : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef ISP_COLOW_FW_FUNCTION_DB_PARAM_T DBType;
  typedef isp_fdcolor_Param FD_COLOR_DBType;
  typedef isp_c3dlut_Param C3D_TBL_DBType;
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
      defined(ISP_HAL_MT6895)
  typedef isp_c3dlut17_Param C3D_TBL17_DBType;
#endif
  typedef isp_color_Param COLOR_TBL_DBType;
  typedef isp_fwcolor_Param FW_COLOR_ENG_DBType;
  typedef isp_fwcolorsat_Param FW_COLORSAT_ENG_DBType;
  typedef isp_fwlmc_Param FW_LMC_ENG_DBType;
  typedef isp_colorparam_Param COLOR_PARAM_DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_TNCS : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef void* DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_TNR : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_swtnr_Param DBType;
  typedef SW_TNR_interpInfo_T InterpInfoType;
};
struct IspGroupType_SWMCNR : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_swmcnr_Param DBType;
};
struct IspGroupType_TSFS : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef void* DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_URZC2T : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef void* DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_URZS2T : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef void* DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_WB : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef void* DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_ME : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_fwme_Param DBType;
  typedef FW_ME_interpInfo_T InterpInfoType;
};
struct IspGroupType_ME_CFG_BI : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_fwmecfgbi_Param DBType;
  typedef FW_ME_CFG_BI_interpInfo_T InterpInfoType;
};
struct IspGroupType_ME_CFG_BS : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_fwmecfgbs_Param DBType;
  typedef void* InterpInfoType;
};
struct IspGroupType_MM : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_fwmm_Param DBType;
  typedef FW_MM_interpInfo_T InterpInfoType;
};

struct IspGroupType_ME_TCY : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_fwmetcy_Param DBType;
  typedef void* InterpInfoType;
};

struct IspGroupType_MSYUV_MSSNR : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_msyuvmssnr_Param DBType;
  typedef MSYUV_MSSNR_interpInfo_T InterpInfoType;
};
struct IspGroupType_MSYUV_MSSNRS : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_msyuvmssnrs_Param DBType;
  typedef MSYUV_MSSNRS_interpInfo_T InterpInfoType;
};
struct IspGroupType_MSYUV_MSCNR : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_msyuvmscnr_Param DBType;
  typedef MSYUV_MSCNR_interpInfo_T InterpInfoType;
};
struct IspGroupType_MSYUV_MSCCR : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_msyuvmsccr_Param DBType;
  typedef MSYUV_MSCCR_interpInfo_T InterpInfoType;
};
struct IspGroupType_MSYUV_MSABF : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_msyuvmsabf_Param DBType;
  typedef MSYUV_MSABF_interpInfo_T InterpInfoType;
};
struct IspGroupType_MSYUV_EE : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef isp_msyuvmsee_Param DBType;
  typedef MSYUV_MSEE_interpInfo_T InterpInfoType;
};
struct IspGroupType_SLK : v1::ITuningDataProvider::IspGroupTypeBase {
  typedef void* DBType;
  typedef void* InterpInfoType;
};

// TODO(MTK) : Jack: finish here

/**
 * Tuning Data Provider is a class to provide the processed data based on the
 * given ISP Group Type "IspGroupType".
 */
class TuningDataProvider : public v1::ITuningDataProvider {
 public:
  static std::shared_ptr<mtk::isphal::v1::ITuningDataProvider> createInstance(
      size_t sensor_index,
      size_t sensor_dev_id,
      uint64_t user_id = 0,
      size_t sensor_id = 0);

  static std::shared_ptr<mtk::isphal::v1_0::TuningDataProvider> createInstance(
      size_t sensor_index,
      size_t sensor_dev_id,
      uint64_t user_id,
      std::shared_ptr<NSIspTuning::IspTuningCustom> isp_tuning_custom,
      size_t sensor_id = 0);

  TuningDataProvider(size_t sensor_index,
                     size_t sensor_dev_id,
                     uint64_t user_id,
                     size_t sensor_id);

  virtual ~TuningDataProvider();

 public:  // Version
  enum : int { Ver = v1::ITuningDataProvider::V0 };

 public:  // re-implementations of ITuningDataProvider
  v1::ITuningDataProvider::Version getVersion() const override {
    return v1::ITuningDataProvider::V0;
  }

 public:
  virtual int updateConfig(IspBlockControl& ctrl,
                           NSIspTuning::IDXCACHE_STAGE& stage);

  virtual void queryTuningIdxAllModuleCamSys(
      uint32_t module_index_count,
      IspBlockControl* ctrl,
      const NSIspTuning::IDXCACHE_STAGE& stage);
  virtual void queryTuningIdxAllModuleImgSys(
      uint32_t module_index_count,
      IspBlockControl* ctrl,
      const NSIspTuning::IDXCACHE_STAGE& stage);

  /**
   * Read the processed tuning data from NVRAM.
   *  @tparam Type of ISP
   *  @tparam Type of NVRAM structure of the given ISP group type, default is
   *      void*.
   *  @param stage, if the ISP module belongs to P1, gives IDXCACHE_STAGE_P1.
   *  @param gid Sub group id to identify the absolute module position.
   *  @param ctrl Isp block controls.
   */
  template <class IspGroupType, class NvramType_T = void*>
  int readData(NvramType_T* p_out,
               NSIspTuning::IDXCACHE_STAGE stage,
               typename IspGroupType::SubGroupId gid =
                   IspGroupType::SubGroupId_Undefined,
               IspBlockControl* ctrl = nullptr);

  template <class IspGroupType, class NvramType_T = void*>
  int readData(
      NvramType_T* p_out,
      NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry,
      NSIspTuning::IDXCACHE_STAGE stage = NSIspTuning::IDXCACHE_STAGE_P1);

  template <typename T>
  int readData(T* p_out,
               EModuleDB_T module,
               const NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry);

  template <typename T>
  int readData(
      T* p_out,
      EModuleDB_T module,
      const NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& qry_with_sys_info);

  bool readDataForFeature(
      void* p_out,
      int data_size,
      EModuleDB_T atms_module,
      const NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& qry_with_sys_info);

  bool readDataForFeature(void* p_out,
                          int data_size,
                          EModuleDB_T atms_module,
                          const NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry);

  void getLatestMappingInfo(CAM_IDX_QRY_COMB_ISP7& output);
  void getLatestMappingInfo(CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& output);
  void getStaticObcOfst(
    int& ofst_r, int& ofst_gr, int& ofst_gb, int& ofst_b);

  void releaseSensorTuningDB(size_t sensor_index, size_t sensor_dev_id);
  void setDNGisReleaseDBEnabled(bool isReleaseDBEnabled);

  /**
   * Retrun the given tparam 'IspGroupType' is need interpolation or not.
   *  @tparam IspGroupType, to specify the ISP block
   */
  template <class IspGroupType>
  bool isInterpolation(typename IspGroupType::SubGroupId =
                           IspGroupType::SubGroupId_Undefined) const;

  void get_ISP_index_db(IDXCACHE_VALTYPE eValType,
                        NSIspTuning::IdxCache* idxmgr,
                        IspBlockControl* ctrl,
                        IDXCACHE_STAGE stage);

  void get_index_with_int_info(IDXCACHE_VALTYPE eValType,
                        NSIspTuning::IdxCache* idxmgr,
                        std::shared_ptr<AllModuleQueryResult>& allresult,
                        CAM_IDX_QRY_COMB_ISP7& qry,
                        interpolation_sys_info& info);

  /**
   * Feature related control to TuningProvider.
   *  @tparam cmd feature conrol type from TuningControlFlow
   *  @tparam arg1 input argument 1
   *  @tparam arg1 input argument 2
   */
  virtual int sendcmd(kTuningProviderCmd_T cmd, intptr_t arg1, intptr_t arg2);

  virtual int sendcmd(kTuningProviderCmd_T cmd,
                      intptr_t arg1, uint32_t sizeArg1,
                      intptr_t arg2, uint32_t sizeArg2);

  void get_module_tuning(
    EModuleDB_T module,
    const std::shared_ptr<AllModuleQueryResult>& allresult,
    void** param,
    int param_size);


  EZoom_T map_Zoom_value2index(uint32_t const zoom_ratio_x100) const;

  static int reloadDBParam(void* object, const debug_PropValues_int* input);
  static int assignDBID(void* object, const debug_PropValues_int* values);
  int runCameraDebugSample();

  static void resetCameraDB(bool use_customized_db);

 private:
  size_t m_sensor_dev_id;  // current sensor id (not sensor index)
  size_t m_sensor_idx;
  uint64_t m_user_id;
  int32_t m_debugEnable;
  int32_t m_debugScenarioEnable;
  int32_t m_i4DbCheckLogEn;
  NSIspTuning::IdxCache m_idxmgr;  // ATMs idx mgr
  std::shared_ptr<NSIspTuning::IspTuningCustom> m_isp_tuning_custom;
  ALL_ISP_INTERVAL m_all_interval;
  mutable std::mutex m_Lock;
  std::string path;
  IspFWTRP* m_pIspFWTRP;
  std::shared_ptr<mtk::isphal::v1_0::ParameterHistoryHandler>
  m_ParameterHistoryHandler;
  std::string m_scenario_preview_history;
  std::string m_scenario_capture_history;
  int32_t m_scenario_count;
  std::string db_vesion_str;
  std::atomic<bool> DNGisReleaseDBEnabled;

 private:
  bool check_ISO_env_info();
  bool check_CT_env_info();

  void calculate_ISP_ISO(IDXCACHE_STAGE stage, IspBlockControl& ctrl);
  void get_all_ISP_ISO_IDX(IDXCACHE_STAGE stage, IspBlockControl& ctrl);
  void get_ISOIdx_neighbor(IspBlockControl& ctrl,
                           uint32_t iso_type,
                           uint32_t iso_group);
  void set_scenario_data(IspBlockControl* ctrl,
       const NSIspTuning::IDXCACHE_STAGE& stage);

  // for ATMS
  EISO_T map_ISO_value2index(uint32_t const iso, EISO_GROUP_T iso_group) const;
  ELV_T map_LV_value2index(int32_t const lv) const;
  EIspLV_T map_LV_value2IspLV_index(int32_t const lv) const;
  ECT_T map_CT_value2index(int32_t const ct) const;
  ERatio_T map_Ratio_value2index(int32_t const ratio) const;
  EToneGain_T map_ToneGain_value2index(int32_t const tone_gain) const;
  EDR_T map_DynamicRange_value2index(int32_t const dynamic_range) const;
  void get_CTIdx_neighbor(IspBlockControl& ctrl, ECT_T const ct_idx);
  void get_LVIdx_neighbor(IspBlockControl& ctrl, ELV_T const lv_idx);
  void get_ZOOMIdx_neighbor(IspBlockControl& ctrl, EZoom_T const zoom_idx);
  void get_RatioIdx_neighbor(IspBlockControl& ctrl,
                             ERatio_T const ratio_idx,
                             uint32_t const ratio);

  void init();

  // for feature control related
  void getNvram_Feature_interpolation(intptr_t arg1, intptr_t output);

  void fwAlgoCalculateTripod(IspBlockControl& ctrl, EAction_T action);
  void getSwMcnrDB(const NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info,
                   isp_swmcnr_Param* p_db_swmcnr);

  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& getMappingInfoByStage(
    IspBlockControl* ctrl, NSIspTuning::IDXCACHE_STAGE stage);
};
};  // namespace v1_0

namespace v1 {
/* Decalre Tuning Data Provider type helper */
template <>
struct TuningDataProviderTypeHelper<v1_0::TuningDataProvider::Ver> {
  typedef v1_0::TuningDataProvider Type;
  enum { Valid = true };
};
};  // namespace v1

};      // namespace isphal
};      // namespace mtk
#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V2_0_TUNING_TUNINGDATAPROVIDER_H_
