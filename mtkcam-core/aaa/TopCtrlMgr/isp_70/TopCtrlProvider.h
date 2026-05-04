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
#ifndef AAA_TOPCTRLMGR_ISP_70_TOPCTRLPROVIDER_H_

#define AAA_TOPCTRLMGR_ISP_70_TOPCTRLPROVIDER_H_

#include <camera_custom_isp_nvram.h>
#include <tuning_mapping/cam_idx_struct_top_ctrl.h>
#include <tuning_mapping/cam_idx_struct_top_dim.h>
#include <mtkcam-interfaces/def/common.h>
#include <isp_tuning/ver1/isp_tuning_custom.h>
#include <pthread.h>
#include <deque>
#include <list>
#include <mutex>
#include <string>
#include <vector>
#include <unordered_map>
#include <map>
#include <bitset>  // std::bitset
#include <utility>
#include <memory>

namespace NSIspTuning {
typedef std::bitset<F_TOP_DB_MODULE_NUM> top_ctrl_db;
typedef std::map<int, int> top_ctrl_feature_map;
typedef std::deque<std::pair<top_control_dimension, int>> top_ctrl_mapping_db;
typedef std::unordered_map<int, int> top_ctrl_id_2_row_data;
typedef std::unordered_map<int, int> top_ctrl_row_2_id_data;
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// Top Control Manager
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class TopCtrlDataProvider {
 public:
  static std::shared_ptr<TopCtrlDataProvider> getInstance();

 private:
  bool m_debugEnable;
  std::vector<top_ctrl_db> top_ctrl_data;
  top_ctrl_feature_map feature_mapping_map;
  top_ctrl_mapping_db mapping_raw_data;
  top_ctrl_id_2_row_data id_2_row_mapping_table;
  top_ctrl_row_2_id_data row_2_id_mapping_table;

 public:  ////
  TopCtrlDataProvider();
  virtual ~TopCtrlDataProvider();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  void* getControl();
  top_ctrl_feature_map* get_feature_mapping_map();
  top_ctrl_mapping_db* get_mapping_raw_data();
  top_ctrl_id_2_row_data* get_id_2_row_mapping_table();
  top_ctrl_row_2_id_data* get_row_2_id_mapping_table();
  bool init();
  void releaseTopCtrlDB();
};

};  // namespace NSIspTuning

#endif  // AAA_TOPCTRLMGR_ISP_70_TOPCTRLPROVIDER_H_
