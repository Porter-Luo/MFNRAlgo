#include "YuvPostAlgo.h"

#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static int clamp_i32(int v, int lo, int hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static int abs_i32(int v) {
  return (v >= 0) ? v : -v;
}

static uint8_t clamp_u8(int v) {
  return (uint8_t)clamp_i32(v, 0, 255);
}

typedef void (*YuvPostRowTask)(int y_begin, int y_end, void* context);

typedef struct YuvPostParallelJob {
  YuvPostRowTask task;
  void* context;
  int y_begin;
  int y_end;
} YuvPostParallelJob;

static void* yuv_post_parallel_entry(void* opaque) {
  YuvPostParallelJob* job = (YuvPostParallelJob*)opaque;
  if (job != NULL && job->task != NULL && job->y_end > job->y_begin) {
    job->task(job->y_begin, job->y_end, job->context);
  }
  return NULL;
}

static int yuv_post_cpu_count(void) {
  long online = sysconf(_SC_NPROCESSORS_ONLN);
  if (online < 1) return 1;
  if (online > 4) return 4;
  return (int)online;
}

static void yuv_post_parallel_rows(int y_begin,
                                   int y_end,
                                   int width,
                                   int min_rows_per_thread,
                                   YuvPostRowTask task,
                                   void* context) {
  int rows = y_end - y_begin;
  int thread_count = 1;
  int max_by_rows = 1;
  int t = 0;
  int created = 0;
  int failed = 0;
  pthread_t* threads = NULL;
  YuvPostParallelJob* jobs = NULL;

  if (task == NULL || rows <= 0) return;
  if (min_rows_per_thread < 16) min_rows_per_thread = 16;
  if (width <= 0 || rows <= min_rows_per_thread ||
      ((long long)width * (long long)rows) < (long long)(512 * 512)) {
    task(y_begin, y_end, context);
    return;
  }

  thread_count = yuv_post_cpu_count();
  max_by_rows = (rows + min_rows_per_thread - 1) / min_rows_per_thread;
  if (thread_count > max_by_rows) thread_count = max_by_rows;
  if (thread_count <= 1) {
    task(y_begin, y_end, context);
    return;
  }

  threads = (pthread_t*)malloc(sizeof(pthread_t) * (size_t)thread_count);
  jobs = (YuvPostParallelJob*)malloc(sizeof(YuvPostParallelJob) *
                                     (size_t)thread_count);
  if (threads == NULL || jobs == NULL) {
    free(threads);
    free(jobs);
    task(y_begin, y_end, context);
    return;
  }

  for (t = 0; t < thread_count; ++t) {
    int by = y_begin + (rows * t) / thread_count;
    int ey = y_begin + (rows * (t + 1)) / thread_count;
    jobs[t].task = task;
    jobs[t].context = context;
    jobs[t].y_begin = by;
    jobs[t].y_end = ey;
    if (pthread_create(&threads[t], NULL, yuv_post_parallel_entry,
                       &jobs[t]) != 0) {
      failed = 1;
      break;
    }
    ++created;
  }

  for (t = 0; t < created; ++t) {
    pthread_join(threads[t], NULL);
  }
  if (failed) {
    task(y_begin, y_end, context);
  }

  free(threads);
  free(jobs);
}

static int scale_by_percent(int value, int scale_percent) {
  return (value * scale_percent + 50) / 100;
}

static int lerp_i32(int a, int b, int x, int x0, int x1) {
  if (x1 <= x0) return a;
  return a + ((b - a) * (x - x0)) / (x1 - x0);
}

static int choose_iso_scale(int iso,
                            int iso_low,
                            int iso_high,
                            int scale_low,
                            int scale_mid,
                            int scale_high) {
  int pivot;
  if (iso <= iso_low) return scale_low;
  if (iso >= iso_high) return scale_high;

  pivot = iso_low + ((iso_high - iso_low) >> 1);
  if (iso <= pivot) {
    return lerp_i32(scale_low, scale_mid, iso, iso_low, pivot);
  }
  return lerp_i32(scale_mid, scale_high, iso, pivot, iso_high);
}

enum {
  LUT_GRID_ISO_BUCKETS = 3,
  LUT_GRID_LUMA_BUCKETS = 4,
  LUT_GRID_SIZE = LUT_GRID_ISO_BUCKETS * LUT_GRID_LUMA_BUCKETS
};

static int resolve_iso_bucket(int scene_iso, int iso_low, int iso_high) {
  if (scene_iso <= 0) return 0;
  if (scene_iso <= iso_low) return 0;
  if (scene_iso <= iso_high) return 1;
  return 2;
}

static int resolve_luma_bucket(int luma, int t1, int t2, int t3) {
  int lt1 = clamp_i32(t1, 8, 96);
  int lt2 = clamp_i32(t2, lt1 + 1, 176);
  int lt3 = clamp_i32(t3, lt2 + 1, 240);
  int y = clamp_i32(luma, 0, 255);
  if (y < lt1) return 0;
  if (y < lt2) return 1;
  if (y < lt3) return 2;
  return 3;
}

static int lookup_luma_iso_lut_delta(const int* lut,
                                     const YuvPostAlgoParams* params,
                                     int pixel_luma) {
  int iso_idx = 0;
  int luma_idx = 0;
  int lut_idx = 0;
  if (lut == NULL || params == NULL) return 0;
  iso_idx = resolve_iso_bucket(params->scene_iso, params->iso_low_threshold,
                               params->iso_high_threshold);
  luma_idx = resolve_luma_bucket(pixel_luma, params->luma_lut_t1,
                                 params->luma_lut_t2, params->luma_lut_t3);
  lut_idx = iso_idx * LUT_GRID_LUMA_BUCKETS + luma_idx;
  if (lut_idx < 0 || lut_idx >= LUT_GRID_SIZE) return 0;
  return clamp_i32(lut[lut_idx], -32, 32);
}

static int estimate_luma_noise_metric(const uint8_t* y_plane,
                                      int width,
                                      int height,
                                      int stride,
                                      int edge_thr) {
  int x = 0;
  int y = 0;
  int step = 4;
  int flat_thr = edge_thr * 2 + 8;
  int sum = 0;
  int cnt = 0;

  if (width < 8 || height < 8) {
    step = 2;
  }

  for (y = 1; y < height - 1; y += step) {
    for (x = 1; x < width - 1; x += step) {
      int c = y_plane[y * stride + x];
      int n = y_plane[(y - 1) * stride + x];
      int s = y_plane[(y + 1) * stride + x];
      int w = y_plane[y * stride + (x - 1)];
      int e = y_plane[y * stride + (x + 1)];
      int grad = abs_i32(e - w) + abs_i32(n - s);
      if (grad <= flat_thr) {
        int avg = (n + s + w + e + 2) >> 2;
        sum += abs_i32(c - avg);
        cnt++;
      }
    }
  }

  if (cnt <= 0) return 0;
  return clamp_i32((sum + (cnt >> 1)) / cnt, 0, 32);
}

static void compute_adaptive_strengths(const uint8_t* y_plane,
                                       int width,
                                       int height,
                                       int stride,
                                       const YuvPostAlgoParams* params,
                                       int* denoise_out,
                                       int* sharpen_out,
                                       int* edge_thr_out,
                                       int* chroma_out,
                                       int* denoise_softness_out,
                                       int* sharpen_edge_thr_out,
                                       int* sharpen_detail_limit_out) {
  int denoise = clamp_i32(params->luma_denoise_strength, 0, 64);
  int sharpen = clamp_i32(params->sharpen_strength, 0, 64);
  int edge_thr = clamp_i32(params->edge_threshold, 0, 64);
  int chroma = clamp_i32(params->chroma_denoise_strength, 0, 64);
  int denoise_softness = clamp_i32(params->denoise_range_softness, 8, 192);
  int sharpen_edge_thr = clamp_i32(params->sharpen_edge_threshold, 0, 64);
  int sharpen_detail_limit = clamp_i32(params->sharpen_detail_limit, 4, 96);

  int iso_low = params->iso_low_threshold;
  int iso_high = params->iso_high_threshold;

  if (iso_low < 50) iso_low = 50;
  if (iso_high <= iso_low) iso_high = iso_low + 1;

  if (params->scene_iso > 0) {
    int iso = params->scene_iso;
    int denoise_scale = choose_iso_scale(
        iso, iso_low, iso_high, params->denoise_scale_low_iso,
        params->denoise_scale_mid_iso, params->denoise_scale_high_iso);
    int sharpen_scale = choose_iso_scale(
        iso, iso_low, iso_high, params->sharpen_scale_low_iso,
        params->sharpen_scale_mid_iso, params->sharpen_scale_high_iso);
    int chroma_scale = choose_iso_scale(
        iso, iso_low, iso_high, params->chroma_scale_low_iso,
        params->chroma_scale_mid_iso, params->chroma_scale_high_iso);
    int softness_scale = choose_iso_scale(iso, iso_low, iso_high, 95, 110, 135);

    denoise = scale_by_percent(denoise, clamp_i32(denoise_scale, 50, 200));
    sharpen = scale_by_percent(sharpen, clamp_i32(sharpen_scale, 50, 200));
    chroma = scale_by_percent(chroma, clamp_i32(chroma_scale, 50, 200));
    denoise_softness =
        scale_by_percent(denoise_softness, clamp_i32(softness_scale, 80, 180));
  }

  if (params->exposure_time_us > 0) {
    int exp_ms = params->exposure_time_us / 1000;
    int exp_boost = clamp_i32((exp_ms - 8) / 4, 0, 8);
    denoise += exp_boost;
    chroma += exp_boost;
    sharpen -= (exp_boost >> 1);
    edge_thr += (exp_boost >> 1);
    denoise_softness += exp_boost * 2;
    sharpen_edge_thr += (exp_boost >> 1);
  }

  if (params->noise_estimation_enable != 0) {
    int noise_metric = estimate_luma_noise_metric(y_plane, width, height, stride,
                                                  edge_thr);
    int adapt = clamp_i32(params->noise_adapt_strength, 0, 64);
    int denoise_boost = (noise_metric * adapt + 32) >> 6;
    int chroma_boost = (noise_metric * adapt + 16) >> 5;
    int sharpen_cut = (noise_metric * adapt + 64) >> 7;

    denoise += denoise_boost;
    chroma += chroma_boost;
    sharpen -= sharpen_cut;
    edge_thr += (denoise_boost >> 2);
    denoise_softness += (denoise_boost << 1);
    sharpen_edge_thr += (sharpen_cut >> 1);
  }

  /* High-ISO reinforce: suppress dirty grain while avoiding noisy sharpening. */
  if (params->scene_iso > iso_high) {
    int iso_over = params->scene_iso - iso_high;
    int iso_over_q6 = clamp_i32((iso_over << 6) / (iso_high + 1), 0, 96);
    int denoise_boost = (16 * iso_over_q6 + 32) >> 6;
    int chroma_boost = (20 * iso_over_q6 + 32) >> 6;
    int sharpen_cut = (18 * iso_over_q6 + 32) >> 6;
    int softness_boost = (40 * iso_over_q6 + 32) >> 6;
    denoise += denoise_boost;
    chroma += chroma_boost;
    sharpen -= sharpen_cut;
    edge_thr += (denoise_boost >> 2);
    denoise_softness += softness_boost;
    sharpen_edge_thr += (sharpen_cut >> 1);
  }

  if (params->exposure_time_us > 20000) {
    int exp_ms = params->exposure_time_us / 1000;
    int long_exp_boost = clamp_i32((exp_ms - 20) / 3, 0, 12);
    denoise += long_exp_boost;
    chroma += (long_exp_boost + 1);
    sharpen -= (long_exp_boost >> 1);
    denoise_softness += (long_exp_boost << 1);
    sharpen_edge_thr += (long_exp_boost >> 1);
  }

  if (params->force_strong_mode != 0) {
    denoise = (denoise < 56) ? 56 : denoise;
    chroma = (chroma < 44) ? 44 : chroma;
    sharpen = (sharpen < 52) ? 52 : sharpen;
    denoise_softness = (denoise_softness < 104) ? 104 : denoise_softness;
    edge_thr = (edge_thr > 8) ? 8 : edge_thr;
    sharpen_edge_thr = (sharpen_edge_thr > 6) ? 6 : sharpen_edge_thr;
    sharpen_detail_limit = (sharpen_detail_limit < 56) ? 56
                                                       : sharpen_detail_limit;
  }

  *denoise_out = clamp_i32(denoise, 0, 64);
  *sharpen_out = clamp_i32(sharpen, 0, 64);
  *edge_thr_out = clamp_i32(edge_thr, 2, 64);
  *chroma_out = clamp_i32(chroma, 0, 64);
  *denoise_softness_out = clamp_i32(denoise_softness, 8, 192);
  *sharpen_edge_thr_out = clamp_i32(sharpen_edge_thr, 0, 64);
  *sharpen_detail_limit_out = clamp_i32(sharpen_detail_limit, 4, 96);
}

static int range_weight(int center,
                        int neighbor,
                        int edge_thr,
                        int base_w,
                        int softness) {
  int diff = abs_i32(center - neighbor);
  int denom = edge_thr + softness;
  if (denom < 8) denom = 8;
  if (diff > (denom * 6)) return 0;

  {
    int w = (base_w * denom + ((denom + diff) >> 1)) / (denom + diff);
    if (diff <= edge_thr) {
      w += 1;
    }
    if (w < 1) w = 1;
    if (w > base_w + 1) w = base_w + 1;
    return w;
  }
}

static int scale_weight(int w, int scale_q6) {
  int out = (w * scale_q6 + 32) >> 6;
  return (out < 1) ? 1 : out;
}

static int edge_aware_luma_denoise(const uint8_t* src,
                                   int stride,
                                   int x,
                                   int y,
                                   int edge_thr,
                                   int softness,
                                   int directional_enable,
                                   int directional_strength) {
  int center = src[y * stride + x];
  int sum = center * 72;
  int wsum = 72;

  int n = src[(y - 1) * stride + x];
  int s = src[(y + 1) * stride + x];
  int w = src[y * stride + (x - 1)];
  int e = src[y * stride + (x + 1)];
  int nw = src[(y - 1) * stride + (x - 1)];
  int ne = src[(y - 1) * stride + (x + 1)];
  int sw = src[(y + 1) * stride + (x - 1)];
  int se = src[(y + 1) * stride + (x + 1)];

  int wn = range_weight(center, n, edge_thr, 20, softness);
  int ws = range_weight(center, s, edge_thr, 20, softness);
  int ww = range_weight(center, w, edge_thr, 20, softness);
  int we = range_weight(center, e, edge_thr, 20, softness);
  int wnw = range_weight(center, nw, edge_thr, 10, softness);
  int wne = range_weight(center, ne, edge_thr, 10, softness);
  int wsw = range_weight(center, sw, edge_thr, 10, softness);
  int wse = range_weight(center, se, edge_thr, 10, softness);

  if (directional_enable != 0 && directional_strength > 0) {
    int gx = abs_i32(e - w);
    int gy = abs_i32(n - s);
    int gd1 = abs_i32(ne - sw);
    int gd2 = abs_i32(nw - se);
    int min_grad = gx;
    int dir = 0; /* 0:horiz, 1:vert, 2:diag1, 3:diag2 */
    int boost = clamp_i32(64 + directional_strength, 64, 112);
    int keep = clamp_i32(64 - (directional_strength >> 2), 40, 64);
    if (gy < min_grad) {
      min_grad = gy;
      dir = 1;
    }
    if (gd1 < min_grad) {
      min_grad = gd1;
      dir = 2;
    }
    if (gd2 < min_grad) {
      dir = 3;
    }

    if (dir == 0) {
      ww = scale_weight(ww, boost);
      we = scale_weight(we, boost);
      wn = scale_weight(wn, keep);
      ws = scale_weight(ws, keep);
      wnw = scale_weight(wnw, keep);
      wne = scale_weight(wne, keep);
      wsw = scale_weight(wsw, keep);
      wse = scale_weight(wse, keep);
    } else if (dir == 1) {
      wn = scale_weight(wn, boost);
      ws = scale_weight(ws, boost);
      ww = scale_weight(ww, keep);
      we = scale_weight(we, keep);
      wnw = scale_weight(wnw, keep);
      wne = scale_weight(wne, keep);
      wsw = scale_weight(wsw, keep);
      wse = scale_weight(wse, keep);
    } else if (dir == 2) {
      wne = scale_weight(wne, boost);
      wsw = scale_weight(wsw, boost);
      wn = scale_weight(wn, keep);
      ws = scale_weight(ws, keep);
      ww = scale_weight(ww, keep);
      we = scale_weight(we, keep);
      wnw = scale_weight(wnw, keep);
      wse = scale_weight(wse, keep);
    } else {
      wnw = scale_weight(wnw, boost);
      wse = scale_weight(wse, boost);
      wn = scale_weight(wn, keep);
      ws = scale_weight(ws, keep);
      ww = scale_weight(ww, keep);
      we = scale_weight(we, keep);
      wne = scale_weight(wne, keep);
      wsw = scale_weight(wsw, keep);
    }
  }

  sum += n * wn + s * ws + w * ww + e * we;
  sum += nw * wnw + ne * wne + sw * wsw + se * wse;
  wsum += wn + ws + ww + we + wnw + wne + wsw + wse;

  if (wsum <= 0) return center;
  return (sum + (wsum >> 1)) / wsum;
}

static int guided_luma_predict(const uint8_t* src,
                               int stride,
                               int x,
                               int y,
                               int guided_eps) {
  int dx = 0;
  int dy = 0;
  int sum = 0;
  int sum2 = 0;
  int center = src[y * stride + x];
  int mean = 0;
  int var = 0;
  int a_q8 = 0;

  if (guided_eps < 1) guided_eps = 1;

  for (dy = -1; dy <= 1; ++dy) {
    for (dx = -1; dx <= 1; ++dx) {
      int v = src[(y + dy) * stride + (x + dx)];
      sum += v;
      sum2 += v * v;
    }
  }

  mean = (sum + 4) / 9;
  var = (sum2 + 4) / 9 - mean * mean;
  if (var < 0) var = 0;

  a_q8 = (var << 8) / (var + guided_eps);
  return mean + ((a_q8 * (center - mean) + 128) >> 8);
}

static int dark_flat_luma_predict(const uint8_t* src,
                                  int width,
                                  int height,
                                  int stride,
                                  int x,
                                  int y) {
  int x_l1 = (x > 0) ? (x - 1) : x;
  int x_r1 = (x + 1 < width) ? (x + 1) : x;
  int x_l2 = (x > 1) ? (x - 2) : x_l1;
  int x_r2 = (x + 2 < width) ? (x + 2) : x_r1;
  int y_u1 = (y > 0) ? (y - 1) : y;
  int y_d1 = (y + 1 < height) ? (y + 1) : y;
  int y_u2 = (y > 1) ? (y - 2) : y_u1;
  int y_d2 = (y + 2 < height) ? (y + 2) : y_d1;

  int center = src[y * stride + x];
  int n1 = src[y_u1 * stride + x];
  int s1 = src[y_d1 * stride + x];
  int w1 = src[y * stride + x_l1];
  int e1 = src[y * stride + x_r1];
  int n2 = src[y_u2 * stride + x];
  int s2 = src[y_d2 * stride + x];
  int w2 = src[y * stride + x_l2];
  int e2 = src[y * stride + x_r2];
  int nw = src[y_u1 * stride + x_l1];
  int ne = src[y_u1 * stride + x_r1];
  int sw = src[y_d1 * stride + x_l1];
  int se = src[y_d1 * stride + x_r1];

  int sum = center * 8;
  int wsum = 8;
  sum += (n1 + s1 + w1 + e1) * 2;
  wsum += 8;
  sum += n2 + s2 + w2 + e2;
  wsum += 4;
  sum += nw + ne + sw + se;
  wsum += 4;
  return (sum + (wsum >> 1)) / wsum;
}

static int calc_dark_flat_boost_weight(int center,
                                       int grad,
                                       int lowlight_thr,
                                       int lowlight_boost,
                                       int edge_thr) {
  int dark_factor = 0;
  int flat_factor = 0;
  int flat_denom = edge_thr * 2 + 12;
  int w = 0;

  if (lowlight_boost <= 0 || center >= lowlight_thr) return 0;
  if (flat_denom < 16) flat_denom = 16;

  dark_factor =
      ((lowlight_thr - center) * 64 + (lowlight_thr >> 1)) / lowlight_thr;
  dark_factor = clamp_i32(dark_factor, 0, 64);
  flat_factor = ((flat_denom - grad) * 64 + (flat_denom >> 1)) / flat_denom;
  flat_factor = clamp_i32(flat_factor, 0, 64);

  w = (dark_factor * lowlight_boost + 32) >> 6;
  w = (w * (32 + flat_factor) + 32) >> 6;
  return clamp_i32(w, 0, 56);
}

static int calc_effective_lowlight_threshold(const YuvPostAlgoParams* params,
                                             int base_thr) {
  int thr = base_thr;
  int iso = 0;
  int exp_ms = 0;
  int iso_boost = 0;
  int exp_boost = 0;

  if (params == NULL) return base_thr;
  iso = params->scene_iso;
  exp_ms = (params->exposure_time_us > 0) ? (params->exposure_time_us / 1000) : 0;

  if (iso > 200) {
    iso_boost = (iso - 200) / 60;
    iso_boost = clamp_i32(iso_boost, 0, 56);
  }
  if (exp_ms > 10) {
    exp_boost = (exp_ms - 10) / 2;
    exp_boost = clamp_i32(exp_boost, 0, 20);
  }

  thr += ((iso_boost * 3) >> 2);
  thr += exp_boost;
  return clamp_i32(thr, 8, 176);
}

static int calc_flat_region_denoise_boost(int center,
                                          int grad,
                                          int edge_thr,
                                          int denoise_softness,
                                          int effective_lowlight_thr) {
  int flat_denom = edge_thr * 2 + 12;
  int flat_factor = 0;
  int softness_factor = 0;
  int luma_factor = 0;
  int boost = 0;

  if (flat_denom < 16) flat_denom = 16;
  flat_factor = ((flat_denom - grad) * 64 + (flat_denom >> 1)) / flat_denom;
  flat_factor = clamp_i32(flat_factor, 0, 64);
  if (flat_factor <= 0) return 0;

  softness_factor = clamp_i32(4 + (denoise_softness >> 5), 4, 12);
  if (center < effective_lowlight_thr) {
    luma_factor = 16;
  } else if (center < (effective_lowlight_thr + 24)) {
    luma_factor = 10;
  } else if (center < 144) {
    luma_factor = 6;
  } else {
    luma_factor = 3;
  }

  boost = (flat_factor * (softness_factor + luma_factor) + 32) >> 6;
  return clamp_i32(boost, 0, 20);
}

static int luma_sharpen_with_guard(const uint8_t* den,
                                   int width,
                                   int x,
                                   int y,
                                   int sharpen_strength,
                                   int texture_sharpen_strength,
                                   int edge_sharpen_strength,
                                   int texture_sharpen_threshold,
                                   int sharpen_edge_thr,
                                   int sharpen_detail_limit,
                                   int halo_suppress,
                                   int lowlight_thr,
                                   int negative_overshoot_limit) {
  int center = den[y * width + x];
  int n = den[(y - 1) * width + x];
  int s = den[(y + 1) * width + x];
  int w = den[y * width + (x - 1)];
  int e = den[y * width + (x + 1)];
  int nw = den[(y - 1) * width + (x - 1)];
  int ne = den[(y - 1) * width + (x + 1)];
  int sw = den[(y + 1) * width + (x - 1)];
  int se = den[(y + 1) * width + (x + 1)];
  int blur = (n + s + w + e + nw + ne + sw + se + 4) >> 3;
  int detail = center - blur;
  int detail_abs = abs_i32(detail);

  int grad = abs_i32(e - w) + abs_i32(n - s);
  int gate = ((grad - sharpen_edge_thr) * 64) / (sharpen_edge_thr + 12);
  int strong_edge_thr = sharpen_edge_thr + 24;
  int gain = 0;
  int texture_gain = 0;
  int edge_gain = 0;
  int texture_mix = 0;
  int edge_mix = 0;

  gate = clamp_i32(gate, 0, 64);
  texture_sharpen_strength = clamp_i32(texture_sharpen_strength, 0, 64);
  edge_sharpen_strength = clamp_i32(edge_sharpen_strength, 0, 64);
  texture_sharpen_threshold = clamp_i32(texture_sharpen_threshold, 1, 32);
  if (grad > strong_edge_thr) {
    int over = grad - strong_edge_thr;
    int atten = clamp_i32(halo_suppress + (over >> 1), 0, 56);
    gate = (gate * (64 - atten) + 32) >> 6;
  }
  if (center < lowlight_thr && grad > sharpen_edge_thr) {
    int dark_edge_atten = clamp_i32(20 + (halo_suppress >> 1), 0, 56);
    gate = (gate * (64 - dark_edge_atten) + 32) >> 6;
  }
  texture_mix = ((texture_sharpen_threshold - detail_abs) * 64 +
                 (texture_sharpen_threshold >> 1)) /
                texture_sharpen_threshold;
  texture_mix = clamp_i32(texture_mix, 0, 64);
  edge_mix = 64 - texture_mix;

  texture_gain = (texture_sharpen_strength * gate + 32) >> 6;
  edge_gain = (edge_sharpen_strength * gate + 32) >> 6;
  if (grad > sharpen_edge_thr && grad <= strong_edge_thr && detail_abs >= 2) {
    int range = strong_edge_thr - sharpen_edge_thr + 1;
    int detail_boost =
        ((strong_edge_thr - grad) * (8 + (texture_sharpen_strength >> 3))) /
        range;
    if (detail_abs >= 6) {
      detail_boost += 2;
    }
    texture_gain = clamp_i32(texture_gain + detail_boost, 0, 80);
  }
  gain = (texture_gain * texture_mix + edge_gain * edge_mix + 32) >> 6;
  if (gain <= 0) {
    gain = (sharpen_strength * gate + 32) >> 6;
  }

  /* Suppress dark/flat noisy sharpening to reduce dirty grain in low light. */
  {
    int flat_thr = sharpen_edge_thr + 10;
    if (center < lowlight_thr && grad < flat_thr) {
      int dark_w = ((lowlight_thr - center) * 64 + (lowlight_thr >> 1)) /
                   (lowlight_thr + 1);
      int flat_w = ((flat_thr - grad) * 64 + (flat_thr >> 1)) / (flat_thr + 1);
      int suppress = (clamp_i32(dark_w, 0, 64) * clamp_i32(flat_w, 0, 64) + 32) >> 6;
      suppress = clamp_i32(suppress, 0, 56);
      gain = (gain * (64 - suppress) + 32) >> 6;
      if (detail_abs <= (texture_sharpen_threshold + 2)) {
        int extra = clamp_i32((suppress * 3) >> 2, 0, 48);
        gain = (gain * (64 - extra) + 32) >> 6;
      }
    }
    if (center < (lowlight_thr + 12) && detail_abs <= 2) {
      gain = (gain * 42 + 32) >> 6;
    }
  }

  detail = clamp_i32(detail, -sharpen_detail_limit, sharpen_detail_limit);
  halo_suppress = clamp_i32(halo_suppress, 0, 64);
  negative_overshoot_limit = clamp_i32(negative_overshoot_limit, 0, 32);

  if (grad > strong_edge_thr) {
    int suppress = clamp_i32(halo_suppress + ((grad - strong_edge_thr) >> 1), 0,
                             56);
    detail = (detail * (64 - suppress) + 32) >> 6;
  }

  /* suppress dark halo around strong edges */
  if (detail < 0 && grad > (sharpen_edge_thr + 12)) {
    detail = (detail * (64 - halo_suppress) + 32) >> 6;
    gain = (gain * (64 - (halo_suppress >> 1)) + 32) >> 6;
  }

  {
    int out = center + ((detail * gain + 32) >> 6);
    int neigh_min = n;
    int neigh_max = n;
    neigh_min = (s < neigh_min) ? s : neigh_min;
    neigh_min = (w < neigh_min) ? w : neigh_min;
    neigh_min = (e < neigh_min) ? e : neigh_min;
    neigh_max = (s > neigh_max) ? s : neigh_max;
    neigh_max = (w > neigh_max) ? w : neigh_max;
    neigh_max = (e > neigh_max) ? e : neigh_max;
    {
      int overshoot = 1 + (sharpen_detail_limit >> 5) + (sharpen_strength >> 5);
      int lo = neigh_min - overshoot;
      int hi = neigh_max + overshoot;
      int darkHaloLo = center - (2 + ((64 - halo_suppress) >> 4));
      if (negative_overshoot_limit > 0) {
        int hardLo = center - negative_overshoot_limit;
        darkHaloLo = (hardLo > darkHaloLo) ? hardLo : darkHaloLo;
      }
      if (grad > strong_edge_thr) {
        int strongEdgeLo = center - 1;
        darkHaloLo = (strongEdgeLo > darkHaloLo) ? strongEdgeLo : darkHaloLo;
      }
      lo = (darkHaloLo > lo) ? darkHaloLo : lo;
      return clamp_i32(out, lo, hi);
    }
  }
}

static int soft_threshold_residual(int residual, int thr) {
  int a = abs_i32(residual);
  if (a <= thr) return 0;
  return (residual >= 0) ? (a - thr) : (thr - a);
}

static int residual_cleanup_predict(const uint8_t* src,
                                    int width,
                                    int x,
                                    int y,
                                    int flat_thr,
                                    int soft_thr,
                                    int cleanup_strength) {
  int center = src[y * width + x];
  int n = src[(y - 1) * width + x];
  int s = src[(y + 1) * width + x];
  int w = src[y * width + (x - 1)];
  int e = src[y * width + (x + 1)];
  int nw = src[(y - 1) * width + (x - 1)];
  int ne = src[(y - 1) * width + (x + 1)];
  int sw = src[(y + 1) * width + (x - 1)];
  int se = src[(y + 1) * width + (x + 1)];
  int grad = abs_i32(e - w) + abs_i32(n - s);
  int avg = ((n + s + w + e) * 2 + nw + ne + sw + se + 6) / 12;
  int residual = center - avg;
  int residual_keep = soft_threshold_residual(residual, soft_thr);
  int pred = avg + residual_keep;
  int local_strength = cleanup_strength;

  if (grad > flat_thr) {
    int atten = clamp_i32(((grad - flat_thr) * 64) / (flat_thr + 12), 0, 56);
    local_strength = (local_strength * (64 - atten) + 32) >> 6;
  }
  if (center < 96) {
    local_strength += (cleanup_strength >> 3);
  }
  local_strength = clamp_i32(local_strength, 0, 64);
  return center + (((pred - center) * local_strength + 32) >> 6);
}

typedef struct YuvPostResidualCopyContext {
  const uint8_t* y_plane;
  uint8_t* work;
  int width;
  int stride;
} YuvPostResidualCopyContext;

static void residual_copy_rows(int y_begin, int y_end, void* opaque) {
  YuvPostResidualCopyContext* ctx = (YuvPostResidualCopyContext*)opaque;
  int y = 0;
  int x = 0;
  if (ctx == NULL || ctx->y_plane == NULL || ctx->work == NULL) return;
  for (y = y_begin; y < y_end; ++y) {
    for (x = 0; x < ctx->width; ++x) {
      ctx->work[y * ctx->width + x] = ctx->y_plane[y * ctx->stride + x];
    }
  }
}

typedef struct YuvPostResidualApplyContext {
  uint8_t* y_plane;
  const uint8_t* work;
  int width;
  int height;
  int stride;
  int flat_thr;
  int soft_thr;
  int cleanup_strength;
} YuvPostResidualApplyContext;

static void residual_apply_rows(int y_begin, int y_end, void* opaque) {
  YuvPostResidualApplyContext* ctx = (YuvPostResidualApplyContext*)opaque;
  int y = 0;
  int x = 0;
  if (ctx == NULL || ctx->y_plane == NULL || ctx->work == NULL) return;
  for (y = y_begin; y < y_end; ++y) {
    for (x = 0; x < ctx->width; ++x) {
      if (y == 0 || y == ctx->height - 1 || x == 0 || x == ctx->width - 1) {
        ctx->y_plane[y * ctx->stride + x] = ctx->work[y * ctx->width + x];
        continue;
      }
      ctx->y_plane[y * ctx->stride + x] = clamp_u8(
          residual_cleanup_predict(ctx->work, ctx->width, x, y,
                                   ctx->flat_thr, ctx->soft_thr,
                                   ctx->cleanup_strength));
    }
  }
}

static void residual_cleanup_pass(uint8_t* y_plane,
                                  int width,
                                  int height,
                                  int stride,
                                  uint8_t* work,
                                  const YuvPostAlgoParams* params) {
  int cleanup_enable = 0;
  int cleanup_strength = 0;
  int flat_thr = 0;
  int soft_thr = 0;
  YuvPostResidualCopyContext copy_ctx;
  YuvPostResidualApplyContext apply_ctx;

  if (y_plane == NULL || work == NULL || params == NULL) return;
  cleanup_enable = (params->residual_cleanup_enable != 0) ? 1 : 0;
  cleanup_strength = clamp_i32(params->residual_cleanup_strength, 0, 64);
  if (cleanup_enable == 0 || cleanup_strength <= 0) return;

  flat_thr = clamp_i32(params->residual_cleanup_flat_threshold, 2, 64);
  soft_thr = clamp_i32(params->residual_cleanup_soft_threshold, 0, 32);

  copy_ctx.y_plane = y_plane;
  copy_ctx.work = work;
  copy_ctx.width = width;
  copy_ctx.stride = stride;
  yuv_post_parallel_rows(0, height, width, 96, residual_copy_rows, &copy_ctx);

  apply_ctx.y_plane = y_plane;
  apply_ctx.work = work;
  apply_ctx.width = width;
  apply_ctx.height = height;
  apply_ctx.stride = stride;
  apply_ctx.flat_thr = flat_thr;
  apply_ctx.soft_thr = soft_thr;
  apply_ctx.cleanup_strength = cleanup_strength;
  yuv_post_parallel_rows(0, height, width, 96, residual_apply_rows, &apply_ctx);
}

static int edge_aware_chroma_denoise(const uint8_t* uv,
                                     int uv_stride,
                                     int idx,
                                     int edge_thr,
                                     int softness) {
  int center = uv[idx];
  int left = uv[idx - 2];
  int right = uv[idx + 2];
  int up = uv[idx - uv_stride];
  int down = uv[idx + uv_stride];
  int ul = uv[idx - uv_stride - 2];
  int ur = uv[idx - uv_stride + 2];
  int dl = uv[idx + uv_stride - 2];
  int dr = uv[idx + uv_stride + 2];

  int sum = center * 72;
  int wsum = 72;

  int wl = range_weight(center, left, edge_thr, 20, softness);
  int wr = range_weight(center, right, edge_thr, 20, softness);
  int wu = range_weight(center, up, edge_thr, 20, softness);
  int wd = range_weight(center, down, edge_thr, 20, softness);
  int wul = range_weight(center, ul, edge_thr, 10, softness);
  int wur = range_weight(center, ur, edge_thr, 10, softness);
  int wdl = range_weight(center, dl, edge_thr, 10, softness);
  int wdr = range_weight(center, dr, edge_thr, 10, softness);

  sum += left * wl + right * wr + up * wu + down * wd;
  sum += ul * wul + ur * wur + dl * wdl + dr * wdr;
  wsum += wl + wr + wu + wd + wul + wur + wdl + wdr;

  if (wsum <= 0) return center;
  return (sum + (wsum >> 1)) / wsum;
}

static int chroma_two_stage_filter_value(const uint8_t* uv,
                                         int uv_stride,
                                         int idx,
                                         int edge_thr,
                                         int softness,
                                         int stage1_strength,
                                         int stage2_strength,
                                         int stage1_edge_relax,
                                         int stage1_softness_boost) {
  int center = uv[idx];
  int den_stage1 = 0;
  int den_stage2 = 0;
  int mid = 0;
  int out = 0;
  int stage1_edge_thr = edge_thr + stage1_edge_relax;
  int stage1_softness = softness + stage1_softness_boost;

  stage1_edge_thr = clamp_i32(stage1_edge_thr, 2, 96);
  stage1_softness = clamp_i32(stage1_softness, 8, 224);
  stage1_strength = clamp_i32(stage1_strength, 0, 64);
  stage2_strength = clamp_i32(stage2_strength, 0, 64);

  den_stage1 =
      edge_aware_chroma_denoise(uv, uv_stride, idx, stage1_edge_thr, stage1_softness);
  den_stage2 = edge_aware_chroma_denoise(uv, uv_stride, idx, edge_thr, softness);
  mid = center + (((den_stage1 - center) * stage1_strength + 32) >> 6);
  out = mid + (((den_stage2 - mid) * stage2_strength + 32) >> 6);
  return clamp_i32(out, 0, 255);
}

static int dark_chroma_neutralize_value(int chroma,
                                        int y_ref,
                                        int lowlight_thr,
                                        int lowlight_boost,
                                        int chroma_strength) {
  int dark_w = 0;
  int boost_w = 0;
  int mix = 0;
  if (lowlight_thr <= 0 || y_ref >= lowlight_thr) {
    return chroma;
  }
  dark_w = ((lowlight_thr - y_ref) * 64 + (lowlight_thr >> 1)) /
           (lowlight_thr + 1);
  dark_w = clamp_i32(dark_w, 0, 64);
  boost_w = clamp_i32(lowlight_boost + (chroma_strength >> 1), 0, 64);
  mix = (dark_w * boost_w + 32) >> 6;
  mix = clamp_i32(mix, 0, 52);
  return clamp_i32(chroma + (((128 - chroma) * mix + 32) >> 6), 0, 255);
}

typedef struct YuvPostLumaDenoiseContext {
  const uint8_t* y_plane;
  uint8_t* tmp;
  const YuvPostAlgoParams* params;
  int width;
  int height;
  int stride;
  int edge_thr;
  int denoise_str;
  int denoise_softness;
  int lowlight_thr;
  int lowlight_boost;
  int directional_enable;
  int directional_strength;
  int luma_iso_lut_enable;
} YuvPostLumaDenoiseContext;

static void luma_denoise_rows(int y_begin, int y_end, void* opaque) {
  YuvPostLumaDenoiseContext* ctx = (YuvPostLumaDenoiseContext*)opaque;
  int y = 0;
  int x = 0;
  if (ctx == NULL || ctx->y_plane == NULL || ctx->tmp == NULL ||
      ctx->params == NULL) {
    return;
  }
  for (y = y_begin; y < y_end; ++y) {
    for (x = 0; x < ctx->width; ++x) {
      int center = ctx->y_plane[y * ctx->stride + x];
      if (y == 0 || y == ctx->height - 1 || x == 0 ||
          x == ctx->width - 1) {
        ctx->tmp[y * ctx->width + x] = (uint8_t)center;
        continue;
      }

      {
        int n = ctx->y_plane[(y - 1) * ctx->stride + x];
        int s = ctx->y_plane[(y + 1) * ctx->stride + x];
        int w = ctx->y_plane[y * ctx->stride + (x - 1)];
        int e = ctx->y_plane[y * ctx->stride + (x + 1)];
        int grad = abs_i32(e - w) + abs_i32(n - s);
        int denoise_lut_delta =
            ctx->luma_iso_lut_enable
                ? lookup_luma_iso_lut_delta(ctx->params->denoise_lut_delta,
                                            ctx->params, center)
                : 0;
        int den = edge_aware_luma_denoise(
            ctx->y_plane, ctx->stride, x, y, ctx->edge_thr,
            ctx->denoise_softness, ctx->directional_enable,
            ctx->directional_strength);
        if (ctx->params->guided_filter_enable != 0) {
          int g = guided_luma_predict(
              ctx->y_plane, ctx->stride, x, y,
              clamp_i32(ctx->params->guided_eps, 1, 1024));
          int mix = clamp_i32(ctx->params->guided_blend_strength, 0, 64);
          den = (den * (64 - mix) + g * mix + 32) >> 6;
        }
        {
          int denoise_local = ctx->denoise_str + denoise_lut_delta;
          int dark_boost_w = 0;
          if (center < ctx->lowlight_thr) {
            denoise_local +=
                ((ctx->lowlight_thr - center) * ctx->lowlight_boost +
                 (ctx->lowlight_thr >> 1)) /
                ctx->lowlight_thr;
          }
          dark_boost_w = calc_dark_flat_boost_weight(
              center, grad, ctx->lowlight_thr, ctx->lowlight_boost,
              ctx->edge_thr);
          if (dark_boost_w > 0) {
            int dark_pred = dark_flat_luma_predict(
                ctx->y_plane, ctx->width, ctx->height, ctx->stride, x, y);
            den = (den * (64 - dark_boost_w) +
                   dark_pred * dark_boost_w + 32) >>
                  6;
            denoise_local += (dark_boost_w >> 2);
          }
          denoise_local += calc_flat_region_denoise_boost(
              center, grad, ctx->edge_thr, ctx->denoise_softness,
              ctx->lowlight_thr);
          denoise_local = clamp_i32(denoise_local, 0, 64);
          ctx->tmp[y * ctx->width + x] = clamp_u8(
              center + (((den - center) * denoise_local + 32) >> 6));
        }
      }
    }
  }
}

typedef struct YuvPostLumaSharpenContext {
  const uint8_t* tmp;
  uint8_t* y_plane;
  const YuvPostAlgoParams* params;
  int width;
  int height;
  int stride;
  int sharpen_str;
  int sharpen_edge_thr;
  int sharpen_detail_limit;
  int halo_suppress;
  int lowlight_thr;
  int dual_sharpen_enable;
  int texture_sharpen_strength;
  int edge_sharpen_strength;
  int texture_sharpen_threshold;
  int negative_overshoot_limit;
  int luma_iso_lut_enable;
} YuvPostLumaSharpenContext;

static void luma_sharpen_rows(int y_begin, int y_end, void* opaque) {
  YuvPostLumaSharpenContext* ctx = (YuvPostLumaSharpenContext*)opaque;
  int y = 0;
  int x = 0;
  if (ctx == NULL || ctx->tmp == NULL || ctx->y_plane == NULL ||
      ctx->params == NULL) {
    return;
  }
  for (y = y_begin; y < y_end; ++y) {
    for (x = 0; x < ctx->width; ++x) {
      if (y == 0 || y == ctx->height - 1 || x == 0 ||
          x == ctx->width - 1) {
        ctx->y_plane[y * ctx->stride + x] = ctx->tmp[y * ctx->width + x];
        continue;
      }

      {
        int center = ctx->tmp[y * ctx->width + x];
        int sharpen_lut_delta =
            ctx->luma_iso_lut_enable
                ? lookup_luma_iso_lut_delta(ctx->params->sharpen_lut_delta,
                                            ctx->params, center)
                : 0;
        int sharpen_local =
            clamp_i32(ctx->sharpen_str + sharpen_lut_delta, 0, 64);
        int sharpen_scale_q6 =
            (ctx->sharpen_str > 0)
                ? clamp_i32((sharpen_local << 6) / ctx->sharpen_str, 32, 192)
                : 64;
        int texture_local = clamp_i32(
            ((ctx->texture_sharpen_strength * sharpen_scale_q6 + 32) >> 6) +
                sharpen_lut_delta,
            0, 64);
        int edge_local = clamp_i32(
            ((ctx->edge_sharpen_strength * sharpen_scale_q6 + 32) >> 6) +
                (sharpen_lut_delta >> 1),
            0, 64);
        int out = 0;
        if (ctx->dual_sharpen_enable == 0) {
          texture_local = sharpen_local;
          edge_local = sharpen_local;
        }
        out = luma_sharpen_with_guard(
            ctx->tmp, ctx->width, x, y, sharpen_local, texture_local,
            edge_local, ctx->texture_sharpen_threshold,
            ctx->sharpen_edge_thr, ctx->sharpen_detail_limit,
            ctx->halo_suppress, ctx->lowlight_thr,
            ctx->negative_overshoot_limit);
        ctx->y_plane[y * ctx->stride + x] = clamp_u8(out);
      }
    }
  }
}

int yuv_post_algo_process_luma(uint8_t* y_plane,
                               int width,
                               int height,
                               int stride,
                               const YuvPostAlgoParams* params) {
  uint8_t* tmp = NULL;

  if (y_plane == NULL || params == NULL) return -1;
  if (width < 3 || height < 3 || stride < width) return -1;

  tmp = (uint8_t*)malloc((size_t)width * (size_t)height);
  if (tmp == NULL) return -2;

  {
    int edge_thr = 0;
    int denoise_str = 0;
    int sharpen_str = 0;
    int chroma_dummy = 0;
    int denoise_softness = 0;
    int sharpen_edge_thr = 0;
    int sharpen_detail_limit = 0;
    int halo_suppress = clamp_i32(params->sharpen_halo_suppress, 0, 64);
    int lowlight_thr = clamp_i32(params->lowlight_luma_threshold, 8, 128);
    int lowlight_boost = clamp_i32(params->lowlight_denoise_boost, 0, 64);
    int directional_enable =
        (params->directional_denoise_enable != 0) ? 1 : 0;
    int directional_strength =
        clamp_i32(params->directional_denoise_strength, 0, 64);
    int dual_sharpen_enable = (params->dual_sharpen_enable != 0) ? 1 : 0;
    int texture_sharpen_strength =
        clamp_i32(params->texture_sharpen_strength, 0, 64);
    int edge_sharpen_strength = clamp_i32(params->edge_sharpen_strength, 0, 64);
    int texture_sharpen_threshold =
        clamp_i32(params->texture_sharpen_threshold, 1, 32);
    int negative_overshoot_limit =
        clamp_i32(params->negative_overshoot_limit, 0, 32);
    int luma_iso_lut_enable = (params->luma_iso_lut_enable != 0) ? 1 : 0;
    int effective_lowlight_thr = 0;
    YuvPostLumaDenoiseContext denoise_ctx;
    YuvPostLumaSharpenContext sharpen_ctx;
    compute_adaptive_strengths(y_plane, width, height, stride, params,
                               &denoise_str, &sharpen_str, &edge_thr,
                               &chroma_dummy, &denoise_softness,
                               &sharpen_edge_thr, &sharpen_detail_limit);
    effective_lowlight_thr =
        calc_effective_lowlight_threshold(params, lowlight_thr);

    denoise_ctx.y_plane = y_plane;
    denoise_ctx.tmp = tmp;
    denoise_ctx.params = params;
    denoise_ctx.width = width;
    denoise_ctx.height = height;
    denoise_ctx.stride = stride;
    denoise_ctx.edge_thr = edge_thr;
    denoise_ctx.denoise_str = denoise_str;
    denoise_ctx.denoise_softness = denoise_softness;
    denoise_ctx.lowlight_thr = effective_lowlight_thr;
    denoise_ctx.lowlight_boost = lowlight_boost;
    denoise_ctx.directional_enable = directional_enable;
    denoise_ctx.directional_strength = directional_strength;
    denoise_ctx.luma_iso_lut_enable = luma_iso_lut_enable;
    yuv_post_parallel_rows(0, height, width, 96, luma_denoise_rows,
                           &denoise_ctx);

    sharpen_ctx.tmp = tmp;
    sharpen_ctx.y_plane = y_plane;
    sharpen_ctx.params = params;
    sharpen_ctx.width = width;
    sharpen_ctx.height = height;
    sharpen_ctx.stride = stride;
    sharpen_ctx.sharpen_str = sharpen_str;
    sharpen_ctx.sharpen_edge_thr = sharpen_edge_thr;
    sharpen_ctx.sharpen_detail_limit = sharpen_detail_limit;
    sharpen_ctx.halo_suppress = halo_suppress;
    sharpen_ctx.lowlight_thr = effective_lowlight_thr;
    sharpen_ctx.dual_sharpen_enable = dual_sharpen_enable;
    sharpen_ctx.texture_sharpen_strength = texture_sharpen_strength;
    sharpen_ctx.edge_sharpen_strength = edge_sharpen_strength;
    sharpen_ctx.texture_sharpen_threshold = texture_sharpen_threshold;
    sharpen_ctx.negative_overshoot_limit = negative_overshoot_limit;
    sharpen_ctx.luma_iso_lut_enable = luma_iso_lut_enable;
    yuv_post_parallel_rows(0, height, width, 96, luma_sharpen_rows,
                           &sharpen_ctx);

    residual_cleanup_pass(y_plane, width, height, stride, tmp, params);
  }

  free(tmp);
  return 0;
}

typedef struct YuvPostChromaContext {
  const uint8_t* y_plane;
  const uint8_t* uv_plane;
  uint8_t* uv_tmp;
  const YuvPostAlgoParams* params;
  int is_nv21;
  int width;
  int y_stride;
  int uv_stride;
  int edge_thr;
  int chroma_str;
  int denoise_softness;
  int luma_iso_lut_enable;
  int two_stage_enable;
  int lowlight_thr;
  int lowlight_boost;
  int stage1_strength;
  int stage2_strength;
  int stage1_edge_relax;
  int stage1_softness_boost;
} YuvPostChromaContext;

static void chroma_process_rows(int y_begin, int y_end, void* opaque) {
  YuvPostChromaContext* ctx = (YuvPostChromaContext*)opaque;
  int y = 0;
  int x = 0;
  if (ctx == NULL || ctx->y_plane == NULL || ctx->uv_plane == NULL ||
      ctx->uv_tmp == NULL || ctx->params == NULL) {
    return;
  }
  for (y = y_begin; y < y_end; ++y) {
    for (x = 2; x < ctx->width - 2; x += 2) {
      int u_idx = y * ctx->uv_stride + x;
      int v_idx = u_idx + 1;
      int y_ref = ctx->y_plane[(y << 1) * ctx->y_stride + x];
      int chroma_lut_delta =
          ctx->luma_iso_lut_enable
              ? lookup_luma_iso_lut_delta(ctx->params->chroma_lut_delta,
                                          ctx->params, y_ref)
              : 0;
      int chroma_local = clamp_i32(ctx->chroma_str + chroma_lut_delta, 0, 64);
      if (ctx->is_nv21) {
        u_idx = y * ctx->uv_stride + x + 1;
        v_idx = y * ctx->uv_stride + x;
      }

      {
        int center = ctx->uv_plane[u_idx];
        int out = 0;
        if (ctx->two_stage_enable != 0) {
          int stg1 = (ctx->stage1_strength > 0)
                         ? ctx->stage1_strength
                         : clamp_i32(chroma_local + 12, 0, 64);
          int stg2 = (ctx->stage2_strength > 0)
                         ? ctx->stage2_strength
                         : clamp_i32(chroma_local >> 1, 0, 64);
          out = chroma_two_stage_filter_value(
              ctx->uv_plane, ctx->uv_stride, u_idx, ctx->edge_thr,
              ctx->denoise_softness, stg1, stg2, ctx->stage1_edge_relax,
              ctx->stage1_softness_boost);
        } else {
          int den = edge_aware_chroma_denoise(
              ctx->uv_plane, ctx->uv_stride, u_idx, ctx->edge_thr,
              ctx->denoise_softness);
          out = center + (((den - center) * chroma_local + 32) >> 6);
        }
        out = dark_chroma_neutralize_value(
            out, y_ref, ctx->lowlight_thr, ctx->lowlight_boost, chroma_local);
        ctx->uv_tmp[u_idx] = clamp_u8(out);
      }

      {
        int center = ctx->uv_plane[v_idx];
        int out = 0;
        if (ctx->two_stage_enable != 0) {
          int stg1 = (ctx->stage1_strength > 0)
                         ? ctx->stage1_strength
                         : clamp_i32(chroma_local + 12, 0, 64);
          int stg2 = (ctx->stage2_strength > 0)
                         ? ctx->stage2_strength
                         : clamp_i32(chroma_local >> 1, 0, 64);
          out = chroma_two_stage_filter_value(
              ctx->uv_plane, ctx->uv_stride, v_idx, ctx->edge_thr,
              ctx->denoise_softness, stg1, stg2, ctx->stage1_edge_relax,
              ctx->stage1_softness_boost);
        } else {
          int den = edge_aware_chroma_denoise(
              ctx->uv_plane, ctx->uv_stride, v_idx, ctx->edge_thr,
              ctx->denoise_softness);
          out = center + (((den - center) * chroma_local + 32) >> 6);
        }
        out = dark_chroma_neutralize_value(
            out, y_ref, ctx->lowlight_thr, ctx->lowlight_boost, chroma_local);
        ctx->uv_tmp[v_idx] = clamp_u8(out);
      }
    }
  }
}

int yuv_post_algo_process_420sp(uint8_t* y_plane,
                                uint8_t* uv_plane,
                                int is_nv21,
                                int width,
                                int height,
                                int y_stride,
                                int uv_stride,
                                const YuvPostAlgoParams* params) {
  int ret = 0;
  int chroma_h = 0;
  uint8_t* uv_tmp = NULL;

  ret = yuv_post_algo_process_luma(y_plane, width, height, y_stride, params);
  if (ret != 0) return ret;

  if (uv_plane == NULL || params->enable_chroma_denoise == 0) return 0;
  if (params->chroma_denoise_strength <= 0) return 0;

  chroma_h = height >> 1;
  if (width < 4 || chroma_h < 3 || uv_stride < width) return 0;

  uv_tmp = (uint8_t*)malloc((size_t)uv_stride * (size_t)chroma_h);
  if (uv_tmp == NULL) return -3;
  memcpy(uv_tmp, uv_plane, (size_t)uv_stride * (size_t)chroma_h);

  {
    int edge_thr = 0;
    int denoise_dummy = 0;
    int sharpen_dummy = 0;
    int chroma_str = 0;
    int denoise_softness = 0;
    int sharpen_edge_thr_dummy = 0;
    int sharpen_detail_limit_dummy = 0;
    int luma_iso_lut_enable = (params->luma_iso_lut_enable != 0) ? 1 : 0;
    int two_stage_enable = (params->chroma_two_stage_enable != 0) ? 1 : 0;
    int lowlight_thr = calc_effective_lowlight_threshold(
        params, clamp_i32(params->lowlight_luma_threshold, 8, 128));
    int lowlight_boost = clamp_i32(params->lowlight_denoise_boost, 0, 64);
    int stage1_strength = clamp_i32(params->chroma_stage1_strength, 0, 64);
    int stage2_strength = clamp_i32(params->chroma_stage2_strength, 0, 64);
    int stage1_edge_relax = clamp_i32(params->chroma_stage1_edge_relax, 0, 32);
    int stage1_softness_boost =
        clamp_i32(params->chroma_stage1_softness_boost, 0, 64);
    YuvPostChromaContext chroma_ctx;
    compute_adaptive_strengths(y_plane, width, height, y_stride, params,
                               &denoise_dummy, &sharpen_dummy, &edge_thr,
                               &chroma_str, &denoise_softness,
                               &sharpen_edge_thr_dummy,
                               &sharpen_detail_limit_dummy);

    chroma_ctx.y_plane = y_plane;
    chroma_ctx.uv_plane = uv_plane;
    chroma_ctx.uv_tmp = uv_tmp;
    chroma_ctx.params = params;
    chroma_ctx.is_nv21 = is_nv21;
    chroma_ctx.width = width;
    chroma_ctx.y_stride = y_stride;
    chroma_ctx.uv_stride = uv_stride;
    chroma_ctx.edge_thr = edge_thr;
    chroma_ctx.chroma_str = chroma_str;
    chroma_ctx.denoise_softness = denoise_softness;
    chroma_ctx.luma_iso_lut_enable = luma_iso_lut_enable;
    chroma_ctx.two_stage_enable = two_stage_enable;
    chroma_ctx.lowlight_thr = lowlight_thr;
    chroma_ctx.lowlight_boost = lowlight_boost;
    chroma_ctx.stage1_strength = stage1_strength;
    chroma_ctx.stage2_strength = stage2_strength;
    chroma_ctx.stage1_edge_relax = stage1_edge_relax;
    chroma_ctx.stage1_softness_boost = stage1_softness_boost;
    yuv_post_parallel_rows(1, chroma_h - 1, width, 64, chroma_process_rows,
                           &chroma_ctx);
  }

  memcpy(uv_plane, uv_tmp, (size_t)uv_stride * (size_t)chroma_h);
  free(uv_tmp);
  return 0;
}
