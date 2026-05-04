#!/bin/bash

curdir=$(realpath $(dirname ${BASH_SOURCE[0]}))

# sync header
version="1.0"
platform="isp7sp"
chip="mt6878"
out="${curdir}/sync_imgsys_header/example/${chip}"

python2 $curdir/sync_imgsys_header/mtk_img_meta_gen.py \
    -d $curdir/sync_imgsys_header/meta_src \
    --v $version \
    --p $platform \
    --c $chip \
    --o $out

mtk_hardware_root=${curdir%/mtkcam-core*}
echo $mtk_hardware_root

mtkcam_hwcore_root=$mtk_hardware_root/mtkcam-hwcore
hwcore_meta_inc=$mtkcam_hwcore_root/imgsys/inc/drv/common/7SP/$chip/

cp $out/drv_hwcore/mtk_img_3a_user_H $hwcore_meta_inc/mtk_img_3a_user.h
cp $out/drv_hwcore/mtk_img_metabuf_H $hwcore_meta_inc/mtk_img_metabuf.h
cp $out/drv_hwcore/mtk_img_reg_user_H $hwcore_meta_inc/mtk_img_reg_user.h
cp $out/drv_hwcore/cam_raw_register_H $hwcore_meta_inc/cam_raw_register.h

# clone to ISP
mtkcam_core_root=$mtk_hardware_root/mtkcam-core
isp_meta_inc=$mtkcam_core_root/aaa/aaahal/include/private/$chip/
core_meta_inc=$mtkcam_core_root/hw/imgstream/src/drv/common/7SP/$chip/include/regmeta/

cp $out/isp/mtk_img_3a_user_H $isp_meta_inc/imgsys/mtk_img_3a_user.h
cp $out/isp/mtk_img_metabuf_H $isp_meta_inc/imgsys/mtk_img_metabuf.h
cp $out/isp/mtk_img_reg_user_H $isp_meta_inc/imgsys/mtk_img_reg_user.h
cp $out/isp/cam_raw_register_H $isp_meta_inc/all/cam_raw_register.h

cp $out/drv_core/mtk_img_3a_user_H $core_meta_inc/mtk_img_3a_user.h
cp $out/drv_core/mtk_img_metabuf_H $core_meta_inc/mtk_img_metabuf.h
cp $out/drv_core/mtk_img_reg_user_H $core_meta_inc/mtk_img_reg_user.h
cp $out/drv_core/cam_raw_register_H $core_meta_inc/cam_raw_register.h

# auto gen json file
$curdir/gen_json.sh $chip
