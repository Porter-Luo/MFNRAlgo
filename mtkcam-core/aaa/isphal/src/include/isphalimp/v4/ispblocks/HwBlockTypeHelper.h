/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein is
 * confidential and proprietary to MediaTek Inc. and/or its licensors. Without
 * the prior written permission of MediaTek inc. and/or its licensors, any
 * reproduction, modification, use or disclosure of MediaTek Software, and
 * information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER
 * ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 * WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 * NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 * RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 * INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES
 * TO LOOK ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 * RECEIVER EXPRESSLY ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO
 * OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK
 * SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE
 * RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE
 * RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE
 * MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE
 * CHARGE PAID BY RECEIVER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_ISPBLOCKS_HWBLOCKTYPEHELPER_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_ISPBLOCKS_HWBLOCKTYPEHELPER_H_

/**
 * Marco to declare ISP register field for duplicated ISP pipeline, and also an
 * alias type 'HwBlockTypeHelper<type_name>::Type' which provides the much
 * easier to inherit. HwBlockTypeHelper<type_name>::Type is:
 *
 *  mtk::isphal::v1::HwBlock<type_name,
 *          TuningBuffer::toCount(offsetof(base_type, first_field)),
 *          TuningBuffer::toCount(sizeof(type_name))>
 *
 * For example, we have BPC in CAM_R1, CAM_R2 ,CAM_R3, DIP_A, and DIP_B however
 * all implementation for these modules are the same but only offsets are
 * different. This macro helps to declare multiple classes much easier, e.g.:
 *
 *  struct cam_reg_bpc_r1_t {
 *     REG_BPC_R1_BPC_BPC_FUNC_CON;
 *     ...
 *  };
 *
 *  MTK_ISPHAL_DECLARE_HWBLOCK(cam_reg_bpc_r1_t, cam_reg_t,
 *      REG_BPC_R1_BPC_BPC_FUNC_CON);
 *
 * And the
 *
 *  HwBlockTypeHelper<cam_reg_bpc_r1_t>::Type
 *
 * would be the alias of
 *
 *  HwBlock<cam_reg_bpc_r1_t, offsetof(cam_reg_t, REG_BPC_R1_BPC_BPC_FUNC_CON),
 *          TuningBuffer::toCount(sizeof(cam_reg_bpc_r1_t))>
 *
 * Then, the template class can be easily declared:
 *
 *  template<class T>
 *  class HwBlockBPC : public HwBlockTypeHelper<T>::Type { ... };
 *
 *  @param type_name The register filed structure name.
 *  @param base_type The base register structure of the given type_name.
 *  @param first_field The first field name, for calculating offset.
 */
#define MTK_ISPHAL_DECLARE_HWBLOCK(type_name, sub_module_cnt, base_type,     \
                                   first_field)                              \
  typedef mtk::isphal::v1::HwBlock<type_name, sub_module_cnt, type_name,     \
                                   TuningBuffer::toCount(                    \
                                       offsetof(base_type, first_field)),    \
                                   TuningBuffer::toCount(sizeof(type_name))> \
      HwBlock_##type_name;                                                   \
  template <>                                                                \
  struct HwBlockTypeHelper<type_name> {                                      \
    typedef HwBlock_##type_name BaseClass;                                   \
    typedef base_type BaseType;                                              \
    typedef type_name StructType;                                            \
  }

#define MTK_ISPHAL_DECLARE_HWBLOCK_V2(type_name, sub_module_cnt, base_type,   \
                                      first_field, struct_name)               \
  typedef mtk::isphal::v1::HwBlock<type_name, sub_module_cnt, struct_name,    \
                                   TuningBuffer::toCount(                     \
                                       offsetof(base_type, first_field)),     \
                                   TuningBuffer::toCount(sizeof(struct_name))>\
      HwBlock_##type_name;                                                    \
  template <>                                                                 \
  struct HwBlockTypeHelper<type_name> {                                       \
    typedef HwBlock_##type_name BaseClass;                                    \
    typedef base_type BaseType;                                               \
    typedef struct_name StructType;                                           \
  }

#define MTK_ISPHAL_DECLARE_HWBLOCK_V3(type_name, sub_module_cnt, base_type,   \
                                      offset, size, struct_name)              \
  typedef mtk::isphal::v1::HwBlock<type_name, sub_module_cnt, struct_name,    \
                                   TuningBuffer::toCount(offset),             \
                                   TuningBuffer::toCount(size)>               \
      HwBlock_##type_name;                                                    \
  template <>                                                                 \
  struct HwBlockTypeHelper<type_name> {                                       \
    typedef HwBlock_##type_name BaseClass;                                    \
    typedef base_type BaseType;                                               \
    typedef struct_name StructType;                                           \
  }

#define MTK_ISPHAL_DECLARE_HWBLOCK_V4(type_name, sub_module_cnt, base_type,   \
                                      offset_reg, size_reg, reg_name,         \
                                      offset_param, size_param, param_name)   \
  typedef mtk::isphal::v1::HwBlock<type_name, sub_module_cnt, reg_name,       \
                                   TuningBuffer::toCount(offset_reg),         \
                                   TuningBuffer::toCount(size_reg),           \
                                   param_name,                                \
                                   TuningBuffer::toCount(offset_param),       \
                                   TuningBuffer::toCount(size_param),         \
                                   base_type>                                 \
      HwBlock_##type_name;                                                    \
  template <>                                                                 \
  struct HwBlockTypeHelper<type_name> {                                       \
    typedef HwBlock_##type_name BaseClass;                                    \
    typedef base_type BaseType;                                               \
    typedef reg_name StructType;                                              \
    typedef param_name ParamType;                                              \
  }

#define MTK_ISPHAL_DECLARE_HWBLOCK_V4_WITH_EXIF(type_name, sub_module_cnt,    \
                                      base_type,   \
                                      offset_reg, size_reg, reg_name,         \
                                      offset_param, size_param, param_name,   \
                                      index_exif, count_exif)                 \
  typedef mtk::isphal::v1::HwBlock<type_name, sub_module_cnt, reg_name,       \
                                   TuningBuffer::toCount(offset_reg),         \
                                   TuningBuffer::toCount(size_reg),           \
                                   param_name,                                \
                                   TuningBuffer::toCount(offset_param),       \
                                   TuningBuffer::toCount(size_param),         \
                                   base_type,                                 \
                                   index_exif,                                \
                                   count_exif>                                \
      HwBlock_##type_name;                                                    \
  template <>                                                                 \
  struct HwBlockTypeHelper<type_name> {                                       \
    typedef HwBlock_##type_name BaseClass;                                    \
    typedef base_type BaseType;                                               \
    typedef reg_name StructType;                                              \
    typedef param_name ParamType;                                             \
  }

#define SET_REG_FROM_DB(reg, db_data, field) \
  p_regs->reg.bits.field = db_data.field;

#define SET_REG_FROM_DB_PTR(reg, db_data, field) \
  p_regs->reg.bits.field = db_data->field;

#define SET_PARAM_FROM_DB(param, db_data, field) \
  p_param->param = db_data.field;

#define SET_PARAM_FROM_DB_PTR(param, db_data, field) \
  p_param->param = db_data->field;

namespace mtk {
namespace isphal {
namespace v1_0 {

/**
 * Type helper for template argument T. Macro 'MTK_ISPHAL_DECLARE_HWBLOCK' would
 * declare template argument HwBlockTypeHelper for the given type.
 *  @BaseClass Base class typename.
 *  @BaseType The base type of the given 'T', might be 'cam_reg_t',
 *      'dip_a_reg_t' or 'dip_b_reg_t'.
 *  @StructType The struct type of the given ISP block, e.g.: cam_obc_r1.
 *  @sa See MTK_ISPHAL_DECLARE_HWBLOCK for more information.
 */
template <class ModuleType>
struct HwBlockTypeHelper {
  typedef void* BaseClass;   // HwBlock<T, index, count>
  typedef void* BaseType;    // e.g.: cam_reg_t, dip_a_reg_t, mfb_reg_t ...
  typedef void* StructType;  // aka ModuleType
  typedef void* ParamType;  // aka ModuleType
};

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk

#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_ISPBLOCKS_HWBLOCKTYPEHELPER_H_
