#!/usr/bin/env python3
"""RAW ROI evaluation tool for RawConditioner before/after dumps.

This tool evaluates three RAW-domain targets:
1. Dark flat ROI noise reduction: MAD/stddev decrease > 10%
2. Edge ROI sharpness preservation: slope drop < 5%
3. Dark chroma ROI stability: R/G and B/G fluctuation decrease > 10%

It reads 16-bit little-endian RAW dumps and is Bayer-aware.
"""

from __future__ import annotations

import argparse
import json
import math
import pathlib
import re
import sys
from dataclasses import asdict, dataclass
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np


EPS = 1e-6


@dataclass(frozen=True)
class Roi:
    x: int
    y: int
    w: int
    h: int

    def clamp_even(self, width: int, height: int) -> "Roi":
        x = max(0, min(self.x, width - 2))
        y = max(0, min(self.y, height - 2))
        w = max(2, min(self.w, width - x))
        h = max(2, min(self.h, height - y))
        if x & 1:
            x -= 1
        if y & 1:
            y -= 1
        if w & 1:
            w -= 1
        if h & 1:
            h -= 1
        w = max(2, min(w, width - x))
        h = max(2, min(h, height - y))
        return Roi(x, y, w, h)

    def half(self) -> "Roi":
        return Roi(self.x // 2, self.y // 2, self.w // 2, self.h // 2)


@dataclass
class Candidate:
    roi: Roi
    mean_luma: float
    texture: float
    edge_energy: float
    edge_dominance: float
    contrast: float


@dataclass
class MetricValue:
    before: float
    after: float
    improvement_pct: float


@dataclass
class EdgeMetric:
    before_slope: float
    after_slope: float
    slope_drop_pct: float
    before_contrast: float
    after_contrast: float
    dominant_axis: str


@dataclass
class ChromaMetric:
    rg_std: MetricValue
    bg_std: MetricValue
    rg_mad: MetricValue
    bg_mad: MetricValue
    combined_std: MetricValue
    combined_mad: MetricValue


@dataclass
class RoiPlacement:
    roi: Roi
    source: str
    reference_roi: Optional[Roi] = None
    dx: int = 0
    dy: int = 0
    score: Optional[float] = None


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Evaluate RawConditioner before/after RAW on ROI metrics."
    )
    parser.add_argument("--before", required=True, help="before.raw path")
    parser.add_argument("--after", required=True, help="after.raw path")
    parser.add_argument("--width", type=int, required=True, help="RAW width")
    parser.add_argument("--height", type=int, required=True, help="RAW height")
    parser.add_argument(
        "--stride-pixels",
        type=int,
        default=0,
        help="optional stride in pixels for each line; default uses width",
    )
    parser.add_argument(
        "--stats",
        help="optional rawcond_*_stats.txt path; used to auto-read bayer and black level",
    )
    parser.add_argument(
        "--bayer",
        default="auto",
        help="Bayer pattern: auto/rggb/grbg/gbrg/bggr/1/2/3/4",
    )
    parser.add_argument(
        "--black-levels",
        default="auto",
        help="black levels: auto or scalar or r,gr,gb,b",
    )
    parser.add_argument(
        "--roi-size",
        type=int,
        default=128,
        help="auto ROI size in RAW pixels, default 128",
    )
    parser.add_argument(
        "--tile-step",
        type=int,
        default=64,
        help="auto ROI tile step in RAW pixels, default 64",
    )
    parser.add_argument("--dark-roi", help="manual dark flat ROI: x,y,w,h")
    parser.add_argument("--edge-roi", help="manual edge ROI: x,y,w,h")
    parser.add_argument("--chroma-roi", help="manual dark chroma ROI: x,y,w,h")
    parser.add_argument(
        "--reference-before",
        help="optional reference before.raw path; use reference ROI + neighborhood search for cross-shot comparison",
    )
    parser.add_argument(
        "--reference-stats",
        help="optional reference stats file; default reuses current bayer/black levels",
    )
    parser.add_argument(
        "--reference-dark-roi",
        help="reference dark flat ROI: x,y,w,h; default auto-select on reference image",
    )
    parser.add_argument(
        "--reference-edge-roi",
        help="reference edge ROI: x,y,w,h; default auto-select on reference image",
    )
    parser.add_argument(
        "--reference-chroma-roi",
        help="reference dark chroma ROI: x,y,w,h; default auto-select on reference image",
    )
    parser.add_argument(
        "--search-radius",
        type=int,
        default=128,
        help="ROI relocation search radius in RAW pixels for cross-shot mode, default 128",
    )
    parser.add_argument(
        "--search-step",
        type=int,
        default=8,
        help="ROI relocation search step in RAW pixels for cross-shot mode, default 8",
    )
    parser.add_argument("--report", help="optional text/markdown report path")
    parser.add_argument("--json", dest="json_path", help="optional json report path")
    return parser.parse_args()


def parse_stats_file(path: str) -> Dict[str, str]:
    data: Dict[str, str] = {}
    with open(path, "r", encoding="utf-8") as fp:
        for line in fp:
            line = line.strip()
            if not line or "=" not in line:
                continue
            key, value = line.split("=", 1)
            data[key.strip()] = value.strip()
    return data


def parse_bayer(value: str) -> str:
    value = value.strip().lower()
    mapping = {
        "1": "rggb",
        "2": "grbg",
        "3": "gbrg",
        "4": "bggr",
        "rggb": "rggb",
        "grbg": "grbg",
        "gbrg": "gbrg",
        "bggr": "bggr",
    }
    if value not in mapping:
        raise ValueError(f"unsupported bayer pattern: {value}")
    return mapping[value]


def resolve_bayer(args: argparse.Namespace, stats: Dict[str, str]) -> str:
    if args.bayer != "auto":
        return parse_bayer(args.bayer)
    if "bayerPattern" in stats:
        return parse_bayer(stats["bayerPattern"])
    raise ValueError("bayer pattern missing; use --bayer or --stats")


def parse_black_levels(value: str) -> Tuple[float, float, float, float]:
    parts = [p.strip() for p in value.split(",") if p.strip()]
    if len(parts) == 1:
        level = float(parts[0])
        return (level, level, level, level)
    if len(parts) != 4:
        raise ValueError(f"invalid black level spec: {value}")
    return tuple(float(p) for p in parts)  # type: ignore[return-value]


def resolve_black_levels(args: argparse.Namespace, stats: Dict[str, str]) -> Tuple[float, float, float, float]:
    if args.black_levels != "auto":
        return parse_black_levels(args.black_levels)
    if "blackLevel" in stats:
        return parse_black_levels(stats["blackLevel"])
    return (0.0, 0.0, 0.0, 0.0)


def load_raw16(path: str, width: int, height: int, stride_pixels: int = 0) -> np.ndarray:
    file_path = pathlib.Path(path)
    data = np.fromfile(file_path, dtype="<u2")
    stride = stride_pixels if stride_pixels > 0 else width
    expected = height * stride
    if data.size != expected:
        raise ValueError(
            f"{file_path} size mismatch: got {data.size} pixels, expected {expected}; "
            f"use --stride-pixels if needed"
        )
    image = data.reshape(height, stride)
    return image[:, :width].astype(np.float32, copy=False)


def parse_roi(text: str) -> Roi:
    numbers = [int(v.strip()) for v in text.split(",")]
    if len(numbers) != 4:
        raise ValueError(f"invalid ROI: {text}")
    return Roi(*numbers)


def normalize_feature(values: np.ndarray) -> np.ndarray:
    values = values.astype(np.float32, copy=False)
    mean = float(np.mean(values))
    std = float(np.std(values))
    if std <= EPS:
        return values - mean
    return (values - mean) / std


def block_mean(raw: np.ndarray) -> np.ndarray:
    h = (raw.shape[0] // 2) * 2
    w = (raw.shape[1] // 2) * 2
    view = raw[:h, :w]
    return (
        view[0::2, 0::2]
        + view[0::2, 1::2]
        + view[1::2, 0::2]
        + view[1::2, 1::2]
    ) * 0.25


def luma_tile(raw: np.ndarray, roi: Roi, black_scalar: float) -> np.ndarray:
    tile = np.maximum(raw[roi.y : roi.y + roi.h, roi.x : roi.x + roi.w] - black_scalar, 0.0)
    return block_mean(tile)


def gradient_stats(tile: np.ndarray) -> Tuple[float, float, float]:
    gx = np.abs(np.diff(tile, axis=1))
    gy = np.abs(np.diff(tile, axis=0))
    gx_sum = float(np.sum(gx))
    gy_sum = float(np.sum(gy))
    total = gx_sum + gy_sum + EPS
    edge_energy = total / max(1, tile.size)
    dominance = max(gx_sum, gy_sum) / total
    contrast = float(np.percentile(tile, 95) - np.percentile(tile, 5))
    texture = edge_energy
    return texture, edge_energy, dominance, contrast


def iter_candidate_rois(width: int, height: int, roi_size: int, tile_step: int) -> Iterable[Roi]:
    roi_size = max(32, roi_size - (roi_size & 1))
    tile_step = max(16, tile_step)
    max_x = max(0, width - roi_size)
    max_y = max(0, height - roi_size)
    margin_x = min(max(roi_size, tile_step * 2), max_x // 2)
    margin_y = min(max(roi_size, tile_step * 2), max_y // 2)
    min_x = margin_x
    min_y = margin_y
    max_search_x = max_x - margin_x
    max_search_y = max_y - margin_y
    if max_search_x < min_x:
        min_x = 0
        max_search_x = max_x
    if max_search_y < min_y:
        min_y = 0
        max_search_y = max_y
    ys = list(range(min_y, max_search_y + 1, tile_step))
    xs = list(range(min_x, max_search_x + 1, tile_step))
    if ys[-1] != max_search_y:
        ys.append(max_search_y)
    if xs[-1] != max_search_x:
        xs.append(max_search_x)
    for y in ys:
        for x in xs:
            yield Roi(x, y, roi_size, roi_size).clamp_even(width, height)


def build_candidates(raw: np.ndarray, roi_size: int, tile_step: int, black_scalar: float) -> List[Candidate]:
    raw_luma = np.maximum(raw - black_scalar, 0.0)
    half = block_mean(raw_luma)
    candidates: List[Candidate] = []
    for roi in iter_candidate_rois(raw.shape[1], raw.shape[0], roi_size, tile_step):
        half_roi = roi.half()
        tile = half[half_roi.y : half_roi.y + half_roi.h, half_roi.x : half_roi.x + half_roi.w]
        if tile.shape[0] < 16 or tile.shape[1] < 16:
            continue
        texture, edge_energy, dominance, contrast = gradient_stats(tile)
        candidates.append(
            Candidate(
                roi=roi,
                mean_luma=float(np.mean(tile)),
                texture=texture,
                edge_energy=edge_energy,
                edge_dominance=dominance,
                contrast=contrast,
            )
        )
    if not candidates:
        raise ValueError("no ROI candidates generated; check width/height")
    return candidates


def iter_search_rois(
    anchor: Roi, width: int, height: int, search_radius: int, search_step: int
) -> Iterable[Roi]:
    radius = max(0, search_radius)
    step = max(2, search_step)
    if step & 1:
        step += 1
    min_x = max(0, anchor.x - radius)
    max_x = min(width - anchor.w, anchor.x + radius)
    min_y = max(0, anchor.y - radius)
    max_y = min(height - anchor.h, anchor.y + radius)
    ys = list(range(min_y, max_y + 1, step))
    xs = list(range(min_x, max_x + 1, step))
    if not ys or ys[-1] != max_y:
        ys.append(max_y)
    if not xs or xs[-1] != max_x:
        xs.append(max_x)
    for y in ys:
        for x in xs:
            yield Roi(x, y, anchor.w, anchor.h).clamp_even(width, height)


def choose_dark_flat_roi(candidates: Sequence[Candidate]) -> Roi:
    dark_threshold = np.percentile([c.mean_luma for c in candidates], 35)
    dark = [c for c in candidates if c.mean_luma <= dark_threshold]
    dark = dark or list(candidates)
    selected = min(dark, key=lambda c: (c.texture, c.contrast, c.mean_luma))
    return selected.roi


def channel_parities(pattern: str) -> Dict[str, Tuple[int, int]]:
    if pattern == "rggb":
        return {"R": (0, 0), "Gr": (0, 1), "Gb": (1, 0), "B": (1, 1)}
    if pattern == "grbg":
        return {"Gr": (0, 0), "R": (0, 1), "B": (1, 0), "Gb": (1, 1)}
    if pattern == "gbrg":
        return {"Gb": (0, 0), "B": (0, 1), "R": (1, 0), "Gr": (1, 1)}
    if pattern == "bggr":
        return {"B": (0, 0), "Gb": (0, 1), "Gr": (1, 0), "R": (1, 1)}
    raise ValueError(f"unsupported pattern: {pattern}")


def extract_channel_plane(
    raw: np.ndarray,
    roi: Roi,
    pattern: str,
    channel: str,
) -> np.ndarray:
    parity_y, parity_x = channel_parities(pattern)[channel]
    start_y = roi.y + ((parity_y - (roi.y & 1)) & 1)
    start_x = roi.x + ((parity_x - (roi.x & 1)) & 1)
    end_y = roi.y + roi.h
    end_x = roi.x + roi.w
    return raw[start_y:end_y:2, start_x:end_x:2]


def extract_channel_planes(
    raw: np.ndarray,
    roi: Roi,
    pattern: str,
    black_levels: Tuple[float, float, float, float],
) -> Dict[str, np.ndarray]:
    planes = {
        "R": extract_channel_plane(raw, roi, pattern, "R") - black_levels[0],
        "Gr": extract_channel_plane(raw, roi, pattern, "Gr") - black_levels[1],
        "Gb": extract_channel_plane(raw, roi, pattern, "Gb") - black_levels[2],
        "B": extract_channel_plane(raw, roi, pattern, "B") - black_levels[3],
    }
    for key in planes:
        planes[key] = np.maximum(planes[key], 0.0)
    return planes


def crop_to_common(*arrays: np.ndarray) -> List[np.ndarray]:
    min_h = min(arr.shape[0] for arr in arrays)
    min_w = min(arr.shape[1] for arr in arrays)
    return [arr[:min_h, :min_w] for arr in arrays]


def median_abs_deviation(values: np.ndarray) -> float:
    median = float(np.median(values))
    return float(np.median(np.abs(values - median)))


def improvement_pct(before: float, after: float) -> float:
    if before <= EPS:
        return 0.0
    return (before - after) / before * 100.0


def metric_value(before: float, after: float) -> MetricValue:
    return MetricValue(before=before, after=after, improvement_pct=improvement_pct(before, after))


def evaluate_dark_flat(
    before: np.ndarray,
    after: np.ndarray,
    roi: Roi,
    pattern: str,
    black_levels: Tuple[float, float, float, float],
) -> Tuple[MetricValue, MetricValue, Dict[str, Dict[str, float]]]:
    before_planes = extract_channel_planes(before, roi, pattern, black_levels)
    after_planes = extract_channel_planes(after, roi, pattern, black_levels)
    channel_detail: Dict[str, Dict[str, float]] = {}
    before_std: List[float] = []
    after_std: List[float] = []
    before_mad: List[float] = []
    after_mad: List[float] = []
    for channel in ("R", "Gr", "Gb", "B"):
        b = before_planes[channel].astype(np.float32, copy=False).reshape(-1)
        a = after_planes[channel].astype(np.float32, copy=False).reshape(-1)
        std_b = float(np.std(b))
        std_a = float(np.std(a))
        mad_b = median_abs_deviation(b)
        mad_a = median_abs_deviation(a)
        channel_detail[channel] = {
            "std_before": std_b,
            "std_after": std_a,
            "std_improvement_pct": improvement_pct(std_b, std_a),
            "mad_before": mad_b,
            "mad_after": mad_a,
            "mad_improvement_pct": improvement_pct(mad_b, mad_a),
        }
        before_std.append(std_b)
        after_std.append(std_a)
        before_mad.append(mad_b)
        after_mad.append(mad_a)
    return (
        metric_value(float(np.mean(before_std)), float(np.mean(after_std))),
        metric_value(float(np.mean(before_mad)), float(np.mean(after_mad))),
        channel_detail,
    )


def chroma_dispersion_score(
    raw: np.ndarray,
    roi: Roi,
    pattern: str,
    black_levels: Tuple[float, float, float, float],
) -> float:
    planes = extract_channel_planes(raw, roi, pattern, black_levels)
    r, gr, gb, b = crop_to_common(planes["R"], planes["Gr"], planes["Gb"], planes["B"])
    g = np.maximum((gr + gb) * 0.5, 4.0)
    rg = r / g
    bg = b / g
    return float(np.std(rg) + np.std(bg))


def chroma_candidate_summary(
    raw: np.ndarray,
    roi: Roi,
    pattern: str,
    black_levels: Tuple[float, float, float, float],
) -> Dict[str, float]:
    planes = extract_channel_planes(raw, roi, pattern, black_levels)
    r, gr, gb, b = crop_to_common(planes["R"], planes["Gr"], planes["Gb"], planes["B"])
    g = np.maximum((gr + gb) * 0.5, 4.0)
    rg = r / g
    bg = b / g
    return {
        "dispersion": float(np.std(rg) + np.std(bg)),
        "rg_median": float(np.median(rg)),
        "bg_median": float(np.median(bg)),
        "mean_luma": float(np.mean(g)),
    }


def choose_dark_chroma_roi(
    raw: np.ndarray,
    candidates: Sequence[Candidate],
    pattern: str,
    black_levels: Tuple[float, float, float, float],
) -> Roi:
    dark_threshold = np.percentile([c.mean_luma for c in candidates], 45)
    texture_threshold = np.percentile([c.texture for c in candidates], 40)
    contrast_threshold = np.percentile([c.contrast for c in candidates], 45)
    eligible = [
        c for c in candidates
        if c.mean_luma <= dark_threshold and
           c.texture <= texture_threshold and
           c.contrast <= contrast_threshold
    ]
    eligible = eligible or list(candidates)
    summaries: List[Tuple[Candidate, Dict[str, float]]] = [
        (candidate, chroma_candidate_summary(raw, candidate.roi, pattern, black_levels))
        for candidate in eligible
    ]
    baseline_rg = float(np.median([summary["rg_median"] for _, summary in summaries]))
    baseline_bg = float(np.median([summary["bg_median"] for _, summary in summaries]))
    baseline_luma = float(np.median([summary["mean_luma"] for _, summary in summaries]))
    best_roi = summaries[0][0].roi
    best_score = -1.0
    for candidate, summary in summaries:
        dispersion = summary["dispersion"]
        texture_penalty = 1.0 + candidate.texture * 0.04
        contrast_penalty = 1.0 + candidate.contrast * 0.004
        neutrality_penalty = 1.0 + 6.0 * (
            abs(summary["rg_median"] - baseline_rg) +
            abs(summary["bg_median"] - baseline_bg)
        )
        luma_penalty = 1.0 + 0.015 * max(0.0, summary["mean_luma"] - baseline_luma)
        score = dispersion / (texture_penalty * contrast_penalty * neutrality_penalty * luma_penalty)
        if score > best_score:
            best_score = score
            best_roi = candidate.roi
    return best_roi


def choose_edge_roi(candidates: Sequence[Candidate]) -> Roi:
    dominant = [c for c in candidates if c.edge_dominance >= 0.65]
    dominant = dominant or list(candidates)
    selected = max(
        dominant,
        key=lambda c: (c.edge_energy * c.edge_dominance * max(c.contrast, 1.0), c.contrast),
    )
    return selected.roi


def feature_distance(lhs: np.ndarray, rhs: np.ndarray) -> float:
    lhs = lhs.astype(np.float32, copy=False)
    rhs = rhs.astype(np.float32, copy=False)
    return float(np.mean((lhs - rhs) ** 2))


def dark_flat_feature(
    raw: np.ndarray, roi: Roi, black_scalar: float
) -> Tuple[np.ndarray, Dict[str, float]]:
    tile = luma_tile(raw, roi, black_scalar)
    texture, _, _, contrast = gradient_stats(tile)
    feature = normalize_feature(tile)
    return feature, {
        "mean_luma": float(np.mean(tile)),
        "texture": texture,
        "contrast": contrast,
    }


def edge_feature(
    raw: np.ndarray, roi: Roi, black_scalar: float
) -> Tuple[np.ndarray, Dict[str, float]]:
    tile = luma_tile(raw, roi, black_scalar)
    gx = np.zeros_like(tile)
    gy = np.zeros_like(tile)
    gx[:, 1:] = tile[:, 1:] - tile[:, :-1]
    gy[1:, :] = tile[1:, :] - tile[:-1, :]
    grad = np.hypot(gx, gy)
    contrast = float(np.percentile(tile, 95) - np.percentile(tile, 5))
    axis = "x" if float(np.sum(np.abs(gx))) >= float(np.sum(np.abs(gy))) else "y"
    feature = np.stack([normalize_feature(tile), normalize_feature(grad)], axis=0)
    return feature, {
        "contrast": contrast,
        "axis": 0.0 if axis == "x" else 1.0,
    }


def chroma_feature(
    raw: np.ndarray,
    roi: Roi,
    pattern: str,
    black_levels: Tuple[float, float, float, float],
) -> Tuple[np.ndarray, Dict[str, float]]:
    planes = extract_channel_planes(raw, roi, pattern, black_levels)
    r, gr, gb, b = crop_to_common(planes["R"], planes["Gr"], planes["Gb"], planes["B"])
    g = np.maximum((gr + gb) * 0.5, 4.0)
    rg = r / g
    bg = b / g
    feature = np.stack(
        [
            normalize_feature(np.log1p(g)),
            normalize_feature(rg),
            normalize_feature(bg),
        ],
        axis=0,
    )
    return feature, {
        "mean_luma": float(np.mean(g)),
        "rg_std": float(np.std(rg)),
        "bg_std": float(np.std(bg)),
    }


def relocate_roi(
    roi_type: str,
    reference_raw: np.ndarray,
    target_raw: np.ndarray,
    reference_roi: Roi,
    width: int,
    height: int,
    search_radius: int,
    search_step: int,
    pattern: str,
    black_levels: Tuple[float, float, float, float],
) -> RoiPlacement:
    black_scalar = float(np.mean(black_levels))
    if roi_type == "dark_flat":
        ref_feature, ref_meta = dark_flat_feature(reference_raw, reference_roi, black_scalar)
    elif roi_type == "edge":
        ref_feature, ref_meta = edge_feature(reference_raw, reference_roi, black_scalar)
    elif roi_type == "dark_chroma":
        ref_feature, ref_meta = chroma_feature(reference_raw, reference_roi, pattern, black_levels)
    else:
        raise ValueError(f"unsupported roi type: {roi_type}")

    best_roi = reference_roi.clamp_even(width, height)
    best_score = math.inf
    radius_norm = max(1.0, float(search_radius))
    for candidate_roi in iter_search_rois(best_roi, width, height, search_radius, search_step):
        if roi_type == "dark_flat":
            cand_feature, cand_meta = dark_flat_feature(target_raw, candidate_roi, black_scalar)
            score = feature_distance(ref_feature, cand_feature)
            score += 0.25 * abs(cand_meta["mean_luma"] - ref_meta["mean_luma"]) / max(
                1.0, ref_meta["mean_luma"]
            )
            score += 0.15 * abs(cand_meta["texture"] - ref_meta["texture"]) / max(
                0.05, ref_meta["texture"] + 0.05
            )
        elif roi_type == "edge":
            cand_feature, cand_meta = edge_feature(target_raw, candidate_roi, black_scalar)
            score = feature_distance(ref_feature, cand_feature)
            score += 0.20 * abs(cand_meta["contrast"] - ref_meta["contrast"]) / max(
                1.0, ref_meta["contrast"]
            )
            score += 0.20 * float(cand_meta["axis"] != ref_meta["axis"])
        else:
            cand_feature, cand_meta = chroma_feature(target_raw, candidate_roi, pattern, black_levels)
            score = feature_distance(ref_feature, cand_feature)
            score += 0.12 * abs(cand_meta["mean_luma"] - ref_meta["mean_luma"]) / max(
                1.0, ref_meta["mean_luma"]
            )
            score += 0.08 * abs(cand_meta["rg_std"] - ref_meta["rg_std"]) / max(
                0.01, ref_meta["rg_std"]
            )
            score += 0.08 * abs(cand_meta["bg_std"] - ref_meta["bg_std"]) / max(
                0.01, ref_meta["bg_std"]
            )
        dx = float(candidate_roi.x - reference_roi.x)
        dy = float(candidate_roi.y - reference_roi.y)
        score += 0.08 * math.hypot(dx, dy) / radius_norm
        if score < best_score:
            best_score = score
            best_roi = candidate_roi
    return RoiPlacement(
        roi=best_roi,
        source="reference_search",
        reference_roi=reference_roi,
        dx=best_roi.x - reference_roi.x,
        dy=best_roi.y - reference_roi.y,
        score=best_score,
    )


def smooth_profile(values: np.ndarray) -> np.ndarray:
    kernel = np.array([1.0, 4.0, 6.0, 4.0, 1.0], dtype=np.float32)
    kernel /= np.sum(kernel)
    return np.convolve(values.astype(np.float32), kernel, mode="same")


def first_crossing(profile: np.ndarray, level: float) -> Optional[float]:
    diff = profile - level
    for idx in range(len(diff) - 1):
        a = diff[idx]
        b = diff[idx + 1]
        if a == 0:
            return float(idx)
        if a * b <= 0:
            denom = abs(a) + abs(b)
            frac = 0.0 if denom <= EPS else abs(a) / denom
            return idx + frac
    return None


def edge_slope(tile: np.ndarray) -> Tuple[float, float, str]:
    gx = np.abs(np.diff(tile, axis=1))
    gy = np.abs(np.diff(tile, axis=0))
    gx_sum = float(np.sum(gx))
    gy_sum = float(np.sum(gy))
    vertical_edge = gx_sum >= gy_sum
    axis = "x" if vertical_edge else "y"
    profile = np.mean(tile, axis=0 if vertical_edge else 1)
    profile = smooth_profile(profile)
    if profile[-1] < profile[0]:
        profile = profile[::-1]
    lo = float(np.min(profile))
    hi = float(np.max(profile))
    contrast = hi - lo
    p10 = lo + 0.1 * contrast
    p90 = lo + 0.9 * contrast
    c10 = first_crossing(profile, p10)
    c90 = first_crossing(profile, p90)
    if c10 is None or c90 is None:
        width = 1.0
    else:
        width = max(abs(c90 - c10), 1.0)
    slope = (p90 - p10) / width if width > 0 else 0.0
    return slope, contrast, axis


def evaluate_edge(before: np.ndarray, after: np.ndarray, roi: Roi, black_scalar: float) -> EdgeMetric:
    before_tile = block_mean(np.maximum(before[roi.y : roi.y + roi.h, roi.x : roi.x + roi.w] - black_scalar, 0.0))
    after_tile = block_mean(np.maximum(after[roi.y : roi.y + roi.h, roi.x : roi.x + roi.w] - black_scalar, 0.0))
    before_slope, before_contrast, axis = edge_slope(before_tile)
    after_slope, after_contrast, _ = edge_slope(after_tile)
    slope_drop = 0.0
    if before_slope > EPS:
        slope_drop = max(0.0, (before_slope - after_slope) / before_slope * 100.0)
    return EdgeMetric(
        before_slope=before_slope,
        after_slope=after_slope,
        slope_drop_pct=slope_drop,
        before_contrast=before_contrast,
        after_contrast=after_contrast,
        dominant_axis=axis,
    )


def evaluate_dark_chroma(
    before: np.ndarray,
    after: np.ndarray,
    roi: Roi,
    pattern: str,
    black_levels: Tuple[float, float, float, float],
) -> ChromaMetric:
    before_planes = extract_channel_planes(before, roi, pattern, black_levels)
    after_planes = extract_channel_planes(after, roi, pattern, black_levels)
    b_r, b_gr, b_gb, b_b = crop_to_common(
        before_planes["R"], before_planes["Gr"], before_planes["Gb"], before_planes["B"]
    )
    a_r, a_gr, a_gb, a_b = crop_to_common(
        after_planes["R"], after_planes["Gr"], after_planes["Gb"], after_planes["B"]
    )

    b_g = np.maximum((b_gr + b_gb) * 0.5, 4.0)
    a_g = np.maximum((a_gr + a_gb) * 0.5, 4.0)
    b_mask = b_g > max(4.0, float(np.median(b_g)) * 0.25)
    a_mask = a_g > max(4.0, float(np.median(a_g)) * 0.25)
    mask = b_mask & a_mask
    if not np.any(mask):
        mask = np.ones_like(b_g, dtype=bool)

    b_rg = (b_r[mask] / b_g[mask]).astype(np.float32)
    b_bg = (b_b[mask] / b_g[mask]).astype(np.float32)
    a_rg = (a_r[mask] / a_g[mask]).astype(np.float32)
    a_bg = (a_b[mask] / a_g[mask]).astype(np.float32)

    rg_std = metric_value(float(np.std(b_rg)), float(np.std(a_rg)))
    bg_std = metric_value(float(np.std(b_bg)), float(np.std(a_bg)))
    rg_mad = metric_value(median_abs_deviation(b_rg), median_abs_deviation(a_rg))
    bg_mad = metric_value(median_abs_deviation(b_bg), median_abs_deviation(a_bg))
    combined_std = metric_value(
        float(np.mean([rg_std.before, bg_std.before])),
        float(np.mean([rg_std.after, bg_std.after])),
    )
    combined_mad = metric_value(
        float(np.mean([rg_mad.before, bg_mad.before])),
        float(np.mean([rg_mad.after, bg_mad.after])),
    )
    return ChromaMetric(
        rg_std=rg_std,
        bg_std=bg_std,
        rg_mad=rg_mad,
        bg_mad=bg_mad,
        combined_std=combined_std,
        combined_mad=combined_mad,
    )


def status_line(ok: bool, target: str) -> str:
    return f"{'PASS' if ok else 'FAIL'} ({target})"


def build_report(
    args: argparse.Namespace,
    before_path: str,
    after_path: str,
    reference_before_path: Optional[str],
    bayer: str,
    black_levels: Tuple[float, float, float, float],
    dark_placement: RoiPlacement,
    edge_placement: RoiPlacement,
    chroma_placement: RoiPlacement,
    dark_std: MetricValue,
    dark_mad: MetricValue,
    dark_detail: Dict[str, Dict[str, float]],
    edge_metric: EdgeMetric,
    chroma_metric: ChromaMetric,
) -> str:
    dark_ok = dark_std.improvement_pct > 10.0 or dark_mad.improvement_pct > 10.0
    edge_ok = edge_metric.slope_drop_pct < 5.0
    chroma_ok = (
        chroma_metric.combined_std.improvement_pct > 10.0
        or chroma_metric.combined_mad.improvement_pct > 10.0
    )

    lines = [
        "# RAW ROI Evaluation",
        "",
        f"- before: `{before_path}`",
        f"- after: `{after_path}`",
        f"- reference before: `{reference_before_path}`" if reference_before_path else "- reference before: `none`",
        f"- size: `{args.width}x{args.height}`",
        f"- bayer: `{bayer}`",
        f"- black levels: `{black_levels[0]:.3f},{black_levels[1]:.3f},{black_levels[2]:.3f},{black_levels[3]:.3f}`",
        "",
        "## ROI",
        f"- dark flat ROI: `{dark_placement.roi.x},{dark_placement.roi.y},{dark_placement.roi.w},{dark_placement.roi.h}`",
        f"- edge ROI: `{edge_placement.roi.x},{edge_placement.roi.y},{edge_placement.roi.w},{edge_placement.roi.h}`",
        f"- dark chroma ROI: `{chroma_placement.roi.x},{chroma_placement.roi.y},{chroma_placement.roi.w},{chroma_placement.roi.h}`",
        "",
    ]
    if reference_before_path:
        lines.extend(
            [
                "## ROI Relocation",
                format_roi_placement("dark flat", dark_placement),
                format_roi_placement("edge", edge_placement),
                format_roi_placement("dark chroma", chroma_placement),
                "",
            ]
        )
    lines.extend(
        [
            "## Dark Flat ROI",
            f"- stddev: before `{dark_std.before:.6f}` -> after `{dark_std.after:.6f}`, improvement `{dark_std.improvement_pct:.2f}%`",
            f"- MAD: before `{dark_mad.before:.6f}` -> after `{dark_mad.after:.6f}`, improvement `{dark_mad.improvement_pct:.2f}%`",
            f"- status: {status_line(dark_ok, 'MAD/stddev decrease > 10%')}",
            "",
            "## Edge ROI",
            f"- dominant axis: `{edge_metric.dominant_axis}`",
            f"- slope: before `{edge_metric.before_slope:.6f}` -> after `{edge_metric.after_slope:.6f}`",
            f"- slope drop: `{edge_metric.slope_drop_pct:.2f}%`",
            f"- contrast: before `{edge_metric.before_contrast:.6f}` -> after `{edge_metric.after_contrast:.6f}`",
            f"- status: {status_line(edge_ok, 'edge slope drop < 5%')}",
            "",
            "## Dark Chroma ROI",
            f"- R/G stddev: before `{chroma_metric.rg_std.before:.6f}` -> after `{chroma_metric.rg_std.after:.6f}`, improvement `{chroma_metric.rg_std.improvement_pct:.2f}%`",
            f"- B/G stddev: before `{chroma_metric.bg_std.before:.6f}` -> after `{chroma_metric.bg_std.after:.6f}`, improvement `{chroma_metric.bg_std.improvement_pct:.2f}%`",
            f"- combined stddev: before `{chroma_metric.combined_std.before:.6f}` -> after `{chroma_metric.combined_std.after:.6f}`, improvement `{chroma_metric.combined_std.improvement_pct:.2f}%`",
            f"- combined MAD: before `{chroma_metric.combined_mad.before:.6f}` -> after `{chroma_metric.combined_mad.after:.6f}`, improvement `{chroma_metric.combined_mad.improvement_pct:.2f}%`",
            f"- status: {status_line(chroma_ok, 'R/G and B/G fluctuation decrease > 10%')}",
            "",
            "## Overall",
            f"- dark flat noise: `{status_line(dark_ok, '>10%')}`",
            f"- edge preservation: `{status_line(edge_ok, '<5%')}`",
            f"- dark chroma: `{status_line(chroma_ok, '>10%')}`",
            "",
            "## Final Image",
            "- 最终图无法只靠 RAW 脚本自动盖棺；仍需人工看暗部是否更干净、文字边是否更糊。",
            "- 建议同场景固定看 3 组：暗墙/天空、暗部文字、暗部彩色物体。",
            "",
            "## Dark Flat Per-Channel",
        ]
    )
    for channel in ("R", "Gr", "Gb", "B"):
        detail = dark_detail[channel]
        lines.append(
            f"- {channel}: std `{detail['std_before']:.6f}` -> `{detail['std_after']:.6f}` "
            f"({detail['std_improvement_pct']:.2f}%), MAD `{detail['mad_before']:.6f}` -> "
            f"`{detail['mad_after']:.6f}` ({detail['mad_improvement_pct']:.2f}%)"
        )
    lines.append("")
    return "\n".join(lines)


def format_roi_placement(name: str, placement: RoiPlacement) -> str:
    if placement.reference_roi is None:
        return (
            f"- {name}: source `{placement.source}`, roi "
            f"`{placement.roi.x},{placement.roi.y},{placement.roi.w},{placement.roi.h}`"
        )
    score_text = "n/a" if placement.score is None else f"{placement.score:.6f}"
    return (
        f"- {name}: source `{placement.source}`, ref "
        f"`{placement.reference_roi.x},{placement.reference_roi.y},{placement.reference_roi.w},{placement.reference_roi.h}`"
        f" -> current `{placement.roi.x},{placement.roi.y},{placement.roi.w},{placement.roi.h}`"
        f", shift `({placement.dx},{placement.dy})`, score `{score_text}`"
    )


def main() -> int:
    args = parse_args()
    stats = parse_stats_file(args.stats) if args.stats else {}
    bayer = resolve_bayer(args, stats)
    black_levels = resolve_black_levels(args, stats)

    before = load_raw16(args.before, args.width, args.height, args.stride_pixels)
    after = load_raw16(args.after, args.width, args.height, args.stride_pixels)

    scalar_black = float(np.mean(black_levels))
    reference_before: Optional[np.ndarray] = None
    reference_before_path: Optional[str] = None

    if args.reference_before:
        reference_before = load_raw16(
            args.reference_before, args.width, args.height, args.stride_pixels
        )
        reference_before_path = args.reference_before

    if reference_before is None:
        current_candidates = build_candidates(before, args.roi_size, args.tile_step, scalar_black)
        dark_placement = (
            RoiPlacement(
                roi=parse_roi(args.dark_roi).clamp_even(args.width, args.height),
                source="manual_current",
            )
            if args.dark_roi
            else RoiPlacement(roi=choose_dark_flat_roi(current_candidates), source="auto_current")
        )
        edge_placement = (
            RoiPlacement(
                roi=parse_roi(args.edge_roi).clamp_even(args.width, args.height),
                source="manual_current",
            )
            if args.edge_roi
            else RoiPlacement(roi=choose_edge_roi(current_candidates), source="auto_current")
        )
        chroma_placement = (
            RoiPlacement(
                roi=parse_roi(args.chroma_roi).clamp_even(args.width, args.height),
                source="manual_current",
            )
            if args.chroma_roi
            else RoiPlacement(
                roi=choose_dark_chroma_roi(before, current_candidates, bayer, black_levels),
                source="auto_current",
            )
        )
    else:
        reference_stats = parse_stats_file(args.reference_stats) if args.reference_stats else {}
        reference_bayer = resolve_bayer(args, reference_stats) if reference_stats else bayer
        reference_black_levels = (
            resolve_black_levels(args, reference_stats) if reference_stats else black_levels
        )
        ref_black_scalar = float(np.mean(reference_black_levels))
        reference_candidates = build_candidates(
            reference_before, args.roi_size, args.tile_step, ref_black_scalar
        )

        reference_dark_roi = (
            parse_roi(args.reference_dark_roi).clamp_even(args.width, args.height)
            if args.reference_dark_roi
            else choose_dark_flat_roi(reference_candidates)
        )
        reference_edge_roi = (
            parse_roi(args.reference_edge_roi).clamp_even(args.width, args.height)
            if args.reference_edge_roi
            else choose_edge_roi(reference_candidates)
        )
        reference_chroma_roi = (
            parse_roi(args.reference_chroma_roi).clamp_even(args.width, args.height)
            if args.reference_chroma_roi
            else choose_dark_chroma_roi(
                reference_before, reference_candidates, reference_bayer, reference_black_levels
            )
        )

        dark_placement = (
            RoiPlacement(
                roi=parse_roi(args.dark_roi).clamp_even(args.width, args.height),
                source="manual_current",
                reference_roi=reference_dark_roi,
                dx=parse_roi(args.dark_roi).clamp_even(args.width, args.height).x - reference_dark_roi.x,
                dy=parse_roi(args.dark_roi).clamp_even(args.width, args.height).y - reference_dark_roi.y,
            )
            if args.dark_roi
            else relocate_roi(
                "dark_flat",
                reference_before,
                before,
                reference_dark_roi,
                args.width,
                args.height,
                args.search_radius,
                args.search_step,
                bayer,
                black_levels,
            )
        )
        edge_placement = (
            RoiPlacement(
                roi=parse_roi(args.edge_roi).clamp_even(args.width, args.height),
                source="manual_current",
                reference_roi=reference_edge_roi,
                dx=parse_roi(args.edge_roi).clamp_even(args.width, args.height).x - reference_edge_roi.x,
                dy=parse_roi(args.edge_roi).clamp_even(args.width, args.height).y - reference_edge_roi.y,
            )
            if args.edge_roi
            else relocate_roi(
                "edge",
                reference_before,
                before,
                reference_edge_roi,
                args.width,
                args.height,
                args.search_radius,
                args.search_step,
                bayer,
                black_levels,
            )
        )
        chroma_placement = (
            RoiPlacement(
                roi=parse_roi(args.chroma_roi).clamp_even(args.width, args.height),
                source="manual_current",
                reference_roi=reference_chroma_roi,
                dx=parse_roi(args.chroma_roi).clamp_even(args.width, args.height).x - reference_chroma_roi.x,
                dy=parse_roi(args.chroma_roi).clamp_even(args.width, args.height).y - reference_chroma_roi.y,
            )
            if args.chroma_roi
            else relocate_roi(
                "dark_chroma",
                reference_before,
                before,
                reference_chroma_roi,
                args.width,
                args.height,
                args.search_radius,
                args.search_step,
                bayer,
                black_levels,
            )
        )

    dark_std, dark_mad, dark_detail = evaluate_dark_flat(
        before, after, dark_placement.roi, bayer, black_levels
    )
    edge_metric = evaluate_edge(before, after, edge_placement.roi, scalar_black)
    chroma_metric = evaluate_dark_chroma(before, after, chroma_placement.roi, bayer, black_levels)

    report = build_report(
        args,
        args.before,
        args.after,
        reference_before_path,
        bayer,
        black_levels,
        dark_placement,
        edge_placement,
        chroma_placement,
        dark_std,
        dark_mad,
        dark_detail,
        edge_metric,
        chroma_metric,
    )
    print(report)

    if args.report:
        pathlib.Path(args.report).write_text(report, encoding="utf-8")

    if args.json_path:
        payload = {
            "before": args.before,
            "after": args.after,
            "size": {"width": args.width, "height": args.height},
            "bayer": bayer,
            "black_levels": list(black_levels),
            "rois": {
                "dark_flat": asdict(dark_placement),
                "edge": asdict(edge_placement),
                "dark_chroma": asdict(chroma_placement),
            },
            "dark_flat": {
                "stddev": asdict(dark_std),
                "mad": asdict(dark_mad),
                "per_channel": dark_detail,
            },
            "edge": asdict(edge_metric),
            "dark_chroma": asdict(chroma_metric),
        }
        pathlib.Path(args.json_path).write_text(
            json.dumps(payload, ensure_ascii=False, indent=2),
            encoding="utf-8",
        )

    return 0


if __name__ == "__main__":
    sys.exit(main())
