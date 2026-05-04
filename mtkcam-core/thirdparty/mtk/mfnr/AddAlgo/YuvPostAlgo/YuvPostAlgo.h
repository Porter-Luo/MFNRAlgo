#ifndef MTKCAM_THIRDPARTY_MTK_MFNR_YUV_POST_ALGO_H_
#define MTKCAM_THIRDPARTY_MTK_MFNR_YUV_POST_ALGO_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct YuvPostAlgoParams {
  int luma_denoise_strength;    /* [0, 64] */
  int sharpen_strength;         /* [0, 64] */
  int edge_threshold;           /* [0, 64] */
  int denoise_range_softness;   /* [8, 192], larger -> weaker range penalty */
  int enable_chroma_denoise;    /* 0 or 1 */
  int chroma_denoise_strength;  /* [0, 64] */
  int sharpen_edge_threshold;   /* [0, 64], independent from edge_threshold */
  int sharpen_detail_limit;     /* [4, 96], independent detail clamp */
  int sharpen_halo_suppress;    /* [0, 64], stronger -> less dark halo */
  int guided_filter_enable;     /* 0 or 1 */
  int guided_eps;               /* [1, 1024] */
  int guided_blend_strength;    /* [0, 64] */
  int lowlight_luma_threshold;  /* [8, 128] */
  int lowlight_denoise_boost;   /* [0, 64] */
  int directional_denoise_enable;    /* 0 or 1 */
  int directional_denoise_strength;  /* [0, 64] */
  int dual_sharpen_enable;           /* 0 or 1 */
  int texture_sharpen_strength;      /* [0, 64] */
  int edge_sharpen_strength;         /* [0, 64] */
  int texture_sharpen_threshold;     /* [1, 32] */
  int negative_overshoot_limit;      /* [0, 32], max darkening */
  int residual_cleanup_enable;       /* 0 or 1 */
  int residual_cleanup_strength;      /* [0, 64] */
  int residual_cleanup_flat_threshold; /* [2, 64] */
  int residual_cleanup_soft_threshold; /* [0, 32] */
  int chroma_two_stage_enable;       /* 0 or 1 */
  int chroma_stage1_strength;         /* [0, 64] */
  int chroma_stage2_strength;         /* [0, 64] */
  int chroma_stage1_edge_relax;       /* [0, 32] */
  int chroma_stage1_softness_boost;   /* [0, 64] */
  int luma_iso_lut_enable;           /* 0 or 1 */
  int luma_lut_t1;                   /* [8, 96] */
  int luma_lut_t2;                   /* [32, 176] */
  int luma_lut_t3;                   /* [64, 240] */
  int denoise_lut_delta[12];         /* [iso_bucket*4 + luma_bucket], [-32, 32] */
  int sharpen_lut_delta[12];         /* [iso_bucket*4 + luma_bucket], [-32, 32] */
  int chroma_lut_delta[12];          /* [iso_bucket*4 + luma_bucket], [-32, 32] */

  /* Dynamic scene info from platform metadata */
  int scene_iso;         /* e.g. 100~6400 */
  int exposure_time_us;  /* e.g. 100~1000000 */

  /* ISO bucket tuning */
  int iso_low_threshold;   /* e.g. 200 */
  int iso_high_threshold;  /* e.g. 1000 */

  /* Percentage scales, [50,200] recommended */
  int denoise_scale_low_iso;
  int denoise_scale_mid_iso;
  int denoise_scale_high_iso;

  int sharpen_scale_low_iso;
  int sharpen_scale_mid_iso;
  int sharpen_scale_high_iso;

  int chroma_scale_low_iso;
  int chroma_scale_mid_iso;
  int chroma_scale_high_iso;

  /* Flat-region noise estimation adaptation */
  int noise_estimation_enable;  /* 0 or 1 */
  int noise_adapt_strength;     /* [0, 64] */

  /* Debug force mode for visibility verification */
  int force_strong_mode;  /* 0 or 1 */
} YuvPostAlgoParams;

int yuv_post_algo_process_luma(uint8_t* y_plane,
                               int width,
                               int height,
                               int stride,
                               const YuvPostAlgoParams* params);

int yuv_post_algo_process_420sp(uint8_t* y_plane,
                                uint8_t* uv_plane,
                                int is_nv21,
                                int width,
                                int height,
                                int y_stride,
                                int uv_stride,
                                const YuvPostAlgoParams* params);

#ifdef __cplusplus
}
#endif

#endif  // MTKCAM_THIRDPARTY_MTK_MFNR_YUV_POST_ALGO_H_
