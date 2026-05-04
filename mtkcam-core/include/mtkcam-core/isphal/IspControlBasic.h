/** COPYRIGHT_DECLARE **/
#ifndef INCLUDE_MTKCAM_CORE_ISPHAL_ISPCONTROLBASIC_H_
#define INCLUDE_MTKCAM_CORE_ISPHAL_ISPCONTROLBASIC_H_

#include <cstdint>  // uint32_t, int32_t

namespace mtk {
namespace isphal {

struct CAMERA_TUNING_FD_INFO_T {
  int32_t YUVsts[15][5];  // face statistic data, only first five face valid
  int8_t fld_GenderLabel[15];
  int32_t fld_GenderInfo[15];
  int32_t fld_rip[15];
  int32_t fld_rop[15];
  int32_t rect[15][4];
  int32_t rect_origin[15][4];
  int32_t GenderNum;
  int32_t LandmarkNum;
  int32_t Face_Leye[15][4];
  int32_t Face_Reye[15][4];
  int32_t Landmark_CV[15];
  int32_t FaceNum;
  int32_t tcy_index;
  uint32_t tcy_uv_gain;
  uint32_t tcy_y_curve[32];
  int32_t FD_source;
  int32_t FD_magicNo;
  bool bAfterWarping;
  bool bISPRecalculation;
};

/**
 * Input config for MSYUV
 */
enum msyuv_dsMode {
    kmsyuv_dsMode2,
    kmsyuv_dsMode4,
    kmsyuv_dsMode42,
    kmsyuv_dsModeSS,
};

};  // namespace isphal
};  // namespace mtk

#endif  // INCLUDE_MTKCAM_CORE_ISPHAL_ISPCONTROLBASIC_H_
