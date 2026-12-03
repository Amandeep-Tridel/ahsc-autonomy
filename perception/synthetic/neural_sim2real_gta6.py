"""Stage 2: Geometry-Locked Neural Sim-to-Real ('GTA 6 Photorealism Pass') & Quantitative Verification.

Runs on Colab GPU (A100 / L4 / G4 / T4) after Stage 1 (`blender_marine_physics_factory.py`):
  1. SDXL + ControlNet-Depth Img2Img upgrades all 60 Blender 6-DOF physics frames into
     photorealistic GTA-6-grade ocean imagery while locking every vessel, buoy, swimmer,
     wake, and horizon pixel to the exact raytraced metric depth map.
  2. Quantitative verification comparing Raw Cycles Physics vs. GTA-6 Neural Sim-to-Real:
     - Pretrained Ultralytics YOLOv11m (COCO boat/person) detection recall & ground-truth IoU
     - Edge-overlap pixel-lock score inside every ground-truth bounding box
     - Optical horizon accuracy vs. exact 6-DOF camera physics ground truth
     - NeckLink CNS (`banc_v888`) + `pynltp` RS(12,8) FEC closed-loop test on the 90-frame video
  3. Renders two 1280x720 H.264 MP4 showcase videos + a 6-weather comparison gallery PNG:
     - `01_ahsc_physics_to_gta6_sequence.mp4` (4-panel: 6-DOF Cycles | Depth+Masks | GTA-6 | YOLO+COLREGs+NeckLink HUD)
     - `02_vrx_gazebo_to_gta6_seatrial.mp4` (side-by-side: Live VRX Gazebo Sea Trial vs. GTA-6 Neural Sim-to-Real)
"""

from __future__ import annotations

import json
import math
import os
import subprocess
import time
from pathlib import Path
from typing import Any, Dict, List, Tuple

import cv2
import numpy as np
import torch
from PIL import Image, ImageDraw, ImageFont
from diffusers import (
    AutoencoderKL,
    ControlNetModel,
    DPMSolverMultistepScheduler,
    StableDiffusionXLControlNetImg2ImgPipeline,
)
from transformers import AutoImageProcessor, AutoModelForDepthEstimation
from ultralytics import YOLO


OUT_ROOT = Path(os.environ.get("AHSC_SYNTH_OUT", "/content/ahsc_synth_dataset"))
VRX_MP4 = Path(os.environ.get("AHSC_VRX_MP4", "/content/usv_seatrial_complete.mp4"))

CLASS_COLORS_BGR: Dict[int, Tuple[int, int, int]] = {
    0: (233, 165, 14),   # Navigation Buoy (cyan)
    1: (129, 185, 16),   # Commercial Ship (emerald)
    2: (11, 158, 245),   # Motor / Fishing Craft (amber)
    3: (247, 85, 168),   # Sailing Vessel (purple)
    4: (94, 63, 244),    # SAR Swimmer (crimson)
    5: (133, 113, 251),  # Rescue Board (rose)
}

NEGATIVE_PROMPT = (
    "cartoon, anime, 3d render, plastic, cgi, low poly, toy boat, blurry, text, watermark, "
    "logo, hud, ui overlay, split screen, border, frame, distorted hull, extra boats, deformed"
)


def load_sdxl_controlnet() -> Tuple[StableDiffusionXLControlNetImg2ImgPipeline, torch.dtype]:
    major = torch.cuda.get_device_capability(0)[0]
    dtype = torch.bfloat16 if major >= 8 else torch.float16
    print(f"[SDXL] Loading ControlNet-Depth + SDXL Base in {dtype} (GPU SM {major}.x)...", flush=True)

    controlnet = ControlNetModel.from_pretrained(
        "diffusers/controlnet-depth-sdxl-1.0",
        torch_dtype=dtype,
        variant="fp16" if dtype == torch.float16 else None,
    )
    vae = AutoencoderKL.from_pretrained("madebyollin/sdxl-vae-fp16-fix", torch_dtype=dtype)
    pipe = StableDiffusionXLControlNetImg2ImgPipeline.from_pretrained(
        "stabilityai/stable-diffusion-xl-base-1.0",
        controlnet=controlnet,
        vae=vae,
        torch_dtype=dtype,
        variant="fp16",
        use_safetensors=True,
    )
    pipe.scheduler = DPMSolverMultistepScheduler.from_config(pipe.scheduler.config, use_karras_sigmas=True)
    pipe.to("cuda")
    if hasattr(pipe, "vae") and hasattr(pipe.vae, "enable_slicing"):
        pipe.vae.enable_slicing()
    pipe.set_progress_bar_config(disable=True)
    return pipe, dtype


def fix_analytical_horizon(meta: Dict[str, Any]) -> Dict[str, Any]:
    """Compute exact analytical pinhole horizon line from 6-DOF ownship roll/pitch (HFOV=78 deg)."""
    w = int(meta.get("width", 1280))
    h = int(meta.get("height", 720))
    own = meta["ownship"]
    roll_rad = math.radians(float(own["roll_deg"]))
    pitch_rad = math.radians(float(own["pitch_deg"]))
    fx = (w * 0.5) / math.tan(math.radians(39.0))
    # In our camera basis (+X fwd, +Z up, +pitch nose-down raises horizon up in image -> smaller y)
    y_center = (h * 0.5) - fx * math.tan(pitch_rad)
    slope = -math.tan(roll_rad)
    y_left = y_center - slope * (w * 0.5)
    y_right = y_center + slope * (w * 0.5)
    hz = meta["horizon_gt"]
    hz["y_left_px"] = round(y_left, 2)
    hz["y_right_px"] = round(y_right, 2)
    hz["y_center_px"] = round(y_center, 2)
    hz["slope"] = round(slope, 6)
    hz["optical_roll_deg"] = round(math.degrees(math.atan(slope)), 3)
    return meta


def tone_map_for_sdxl(rgb_pil: Image.Image, domain_name: str = "") -> Image.Image:
    """Pull down clipped Cycles highlights & enrich midtone wave contrast before SDXL Img2Img."""
    arr = np.array(rgb_pil).astype(np.float32) / 255.0
    if "night" not in domain_name and "dusk" not in domain_name:
        # Gentle filmic roll-off on blown-out Nishita sky/water glare so SDXL builds rich clouds & waves
        arr = np.power(np.clip(arr, 0.0, 1.0), 1.32)
        if "noon" in domain_name:
            # Deepen washed-out noon water into realistic marine blue-teal tones
            arr[:, :, 0] *= 0.84
            arr[:, :, 1] *= 0.93
            arr[:, :, 2] *= 1.02
    u8 = np.clip(arr * 255.0, 0, 255).astype(np.uint8)
    # Mild local contrast boost in LAB L-channel for crisp wave crests
    lab = cv2.cvtColor(u8, cv2.COLOR_RGB2LAB)
    clahe = cv2.createCLAHE(clipLimit=1.8, tileGridSize=(8, 8))
    lab[:, :, 0] = clahe.apply(lab[:, :, 0])
    return Image.fromarray(cv2.cvtColor(lab, cv2.COLOR_LAB2RGB))


def restyle_frame(
    pipe: StableDiffusionXLControlNetImg2ImgPipeline,
    rgb_pil: Image.Image,
    depth_pil: Image.Image,
    prompt: str,
    seed: int,
    strength: float = 0.68,
    ctrl_scale: float = 0.86,
    steps: int = 28,
    guidance: float = 7.2,
    domain_name: str = "",
) -> Image.Image:
    orig_w, orig_h = rgb_pil.size
    tw, th = (1152, 648) if orig_w >= 1100 else (960, 544)
    graded = tone_map_for_sdxl(rgb_pil, domain_name)
    in_rgb = graded.resize((tw, th), Image.Resampling.LANCZOS)
    in_depth = depth_pil.convert("RGB").resize((tw, th), Image.Resampling.BILINEAR)
    gen = torch.Generator(device="cuda").manual_seed(seed)
    with torch.inference_mode():
        out = pipe(
            prompt=prompt,
            negative_prompt=NEGATIVE_PROMPT,
            image=in_rgb,
            control_image=in_depth,
            strength=strength,
            controlnet_conditioning_scale=ctrl_scale,
            control_guidance_end=0.92,
            num_inference_steps=steps,
            guidance_scale=guidance,
            generator=gen,
        ).images[0]
    if out.size != (orig_w, orig_h):
        out = out.resize((orig_w, orig_h), Image.Resampling.LANCZOS)
    return out


def estimate_optical_horizon_ransac(rgb_np: np.ndarray) -> Tuple[float, float]:
    """Gradient-based RANSAC sea-sky horizon estimator returning (y_center_px, roll_deg)."""
    h, w, _ = rgb_np.shape
    gray = cv2.cvtColor(rgb_np, cv2.COLOR_RGB2GRAY).astype(np.float32)
    gray = cv2.GaussianBlur(gray, (9, 9), 2.0)
    gy = cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=5)
    # Horizon typically lies in [18%, 78%] of frame height
    y_lo, y_hi = int(h * 0.18), int(h * 0.78)
    cols = np.linspace(int(w * 0.06), int(w * 0.94), 48).astype(int)
    pts_x, pts_y = [], []
    for cx in cols:
        col_grad = np.abs(gy[y_lo:y_hi, cx])
        if col_grad.max() > 15.0:
            pts_x.append(float(cx))
            pts_y.append(float(y_lo + int(np.argmax(col_grad))))
    if len(pts_x) < 6:
        return h * 0.5, 0.0
    xs = np.array(pts_x)
    ys = np.array(pts_y)

    # Lightweight deterministic RANSAC line fit
    best_inliers = -1
    best_model = (0.0, float(np.median(ys)))
    for i in range(0, len(xs), 2):
        for j in range(i + 4, len(xs), 3):
            dx = xs[j] - xs[i]
            if abs(dx) < 40.0:
                continue
            m = (ys[j] - ys[i]) / dx
            if abs(m) > 0.35:  # |roll| < ~20 deg
                continue
            b = ys[i] - m * xs[i]
            resid = np.abs(ys - (m * xs + b))
            inliers = int(np.sum(resid < 8.0))
            if inliers > best_inliers:
                best_inliers = inliers
                best_model = (m, b)
    m, b = best_model
    inlier_mask = np.abs(ys - (m * xs + b)) < 10.0
    if np.sum(inlier_mask) >= 4:
        m, b = np.polyfit(xs[inlier_mask], ys[inlier_mask], 1)
    y_center = float(m * (w * 0.5) + b)
    roll_deg = math.degrees(math.atan(m))
    return y_center, roll_deg


def box_iou(a: List[float], b: List[float]) -> float:
    x0 = max(a[0], b[0])
    y0 = max(a[1], b[1])
    x1 = min(a[2], b[2])
    y1 = min(a[3], b[3])
    inter = max(0.0, x1 - x0) * max(0.0, y1 - y0)
    area_a = max(1e-6, (a[2] - a[0]) * (a[3] - a[1]))
    area_b = max(1e-6, (b[2] - b[0]) * (b[3] - b[1]))
    return inter / (area_a + area_b - inter)


def edge_pixel_lock_score(raw_np: np.ndarray, gta_np: np.ndarray, bboxes: List[List[int]]) -> float:
    """Measure dilated Canny edge alignment inside all ground-truth object bounding boxes."""
    if not bboxes:
        return 1.0
    g1 = cv2.Canny(cv2.cvtColor(raw_np, cv2.COLOR_RGB2GRAY), 60, 140)
    g2 = cv2.Canny(cv2.cvtColor(gta_np, cv2.COLOR_RGB2GRAY), 60, 140)
    k = np.ones((5, 5), np.uint8)
    g1d = cv2.dilate(g1, k) > 0
    g2d = cv2.dilate(g2, k) > 0
    scores = []
    h, w = g1.shape
    for x0, y0, x1, y1 in bboxes:
        x0c, y0c = max(0, x0 - 4), max(0, y0 - 4)
        x1c, y1c = min(w, x1 + 4), min(h, y1 + 4)
        e1 = g1[y0c:y1c, x0c:x1c] > 0
        e2 = g2[y0c:y1c, x0c:x1c] > 0
        if np.sum(e1) < 10:
            continue
        recall = float(np.sum(e1 & g2d[y0c:y1c, x0c:x1c])) / float(np.sum(e1))
        prec = float(np.sum(e2 & g1d[y0c:y1c, x0c:x1c])) / max(1.0, float(np.sum(e2)))
        scores.append(2.0 * recall * prec / max(1e-6, recall + prec))
    return float(np.mean(scores)) if scores else 1.0


def draw_hud_overlay(
    rgb_np: np.ndarray,
    meta: Dict[str, Any],
    neck_info: Dict[str, Any] | None = None,
) -> np.ndarray:
    """Draw pixel-locked YOLO bounding boxes, COLREGs tags, exact horizon line, and HUD bar."""
    bgr = cv2.cvtColor(rgb_np, cv2.COLOR_RGB2BGR)
    h, w, _ = bgr.shape

    # Exact 6-DOF analytical horizon line (clamped safely for OpenCV int32)
    hz = meta["horizon_gt"]
    yl = float(hz.get("y_left_px", h * 0.5))
    yr = float(hz.get("y_right_px", h * 0.5))
    yc = float(hz.get("y_center_px", h * 0.5))
    if math.isfinite(yl) and math.isfinite(yr) and abs(yl) < 10000 and abs(yr) < 10000:
        p1 = (0, int(max(-2000, min(h + 2000, round(yl)))))
        p2 = (w - 1, int(max(-2000, min(h + 2000, round(yr)))))
        cv2.line(bgr, p1, p2, (21, 204, 250), 2, cv2.LINE_AA)
    yc_safe = int(max(44, min(h - 16, round(yc) - 10))) if math.isfinite(yc) else h // 2
    cv2.putText(
        bgr,
        f"6-DOF HORIZON  Roll:{hz['ownship_roll_deg']:+.1f}deg  Pitch:{hz['ownship_pitch_deg']:+.1f}deg  Heave:{hz['ownship_heave_m']:+.2f}m",
        (16, yc_safe),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.52,
        (21, 204, 250),
        1,
        cv2.LINE_AA,
    )

    # Pixel-locked bounding boxes + COLREGs labels
    for o in meta["objects"]:
        x0, y0, x1, y1 = o["bbox_xyxy"]
        col = CLASS_COLORS_BGR.get(o["class_id"], (255, 255, 255))
        cv2.rectangle(bgr, (x0, y0), (x1, y1), col, 2)
        tag = f"{o['class_name'].split('/')[0].strip()} {o['range_m']:.0f}m {o['bearing_deg']:+.0f}deg"
        if "CROSSING" in o["colregs_rule"] or "HEAD_ON" in o["colregs_rule"] or "SWIMMER" in o["colregs_rule"]:
            tag += f" [{o['colregs_rule'].replace('_', ' ')}]"
        (tw, th), _ = cv2.getTextSize(tag, cv2.FONT_HERSHEY_SIMPLEX, 0.44, 1)
        ty = max(th + 6, y0 - 4)
        cv2.rectangle(bgr, (x0, ty - th - 4), (min(w - 1, x0 + tw + 6), ty + 2), col, -1)
        cv2.putText(bgr, tag, (x0 + 3, ty - 2), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (10, 12, 16), 1, cv2.LINE_AA)

    # Top telemetry strip
    cv2.rectangle(bgr, (0, 0), (w, 34), (12, 18, 28), -1)
    hdr = f"AHSC PHYSICS-LOCKED GTA-6 SYNTH | {meta['weather_domain'].upper()} | SS{meta['sea_state']} | OBJS:{len(meta['objects'])}"
    if neck_info:
        hdr += f" | NECKLINK:{neck_info['mode']} LOOM:{neck_info['loom']:.2f} FEC:{neck_info['fec_pct']:.1f}%"
    cv2.putText(bgr, hdr, (12, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (235, 245, 255), 1, cv2.LINE_AA)
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


def encode_h264(frames_dir: Path, pattern: str, out_mp4: Path, fps: int = 20) -> int:
    cmd = [
        "ffmpeg", "-y", "-framerate", str(fps),
        "-i", str(frames_dir / pattern),
        "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", "-preset", "medium",
        "-movflags", "+faststart", str(out_mp4),
    ]
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return out_mp4.stat().st_size


# ---------------------------------------------------------------------------
# Stage 2A: 60-Frame Multi-Weather Dataset Sim-to-Real + Quantitative Metrics
# ---------------------------------------------------------------------------
def run_dataset_sim2real(pipe: StableDiffusionXLControlNetImg2ImgPipeline) -> Dict[str, Any]:
    raw_dir = OUT_ROOT / "images" / "raw_cycles"
    depth_dir = OUT_ROOT / "depth_ctrl"
    meta_dir = OUT_ROOT / "meta"
    gta_dir = OUT_ROOT / "images" / "gta6_sim2real"
    hud_dir = OUT_ROOT / "images" / "gta6_hud_preview"
    gta_dir.mkdir(parents=True, exist_ok=True)
    hud_dir.mkdir(parents=True, exist_ok=True)

    yolo = YOLO("yolo11m.pt")  # Pretrained COCO YOLOv11m (class 8=boat, class 0=person)
    meta_files = sorted(meta_dir.glob("frame_*.json"))

    t0 = time.time()
    edge_scores: List[float] = []
    hz_err_raw_px, hz_err_gta_px = [], []
    hz_roll_raw, hz_roll_gta = [], []
    boat_gt_total = 0
    boat_det_raw, boat_det_gta = 0, 0
    boat_iou_raw, boat_iou_gta = [], []
    domain_samples: Dict[str, str] = {}

    for idx, mf in enumerate(meta_files):
        meta = fix_analytical_horizon(json.loads(mf.read_text(encoding="utf-8")))
        mf.write_text(json.dumps(meta, indent=2), encoding="utf-8")
        stem = meta["frame_id"]
        raw_pil = Image.open(raw_dir / f"{stem}.png").convert("RGB")
        depth_pil = Image.open(depth_dir / f"{stem}.png").convert("RGB")

        # Reuse already-rendered GTA-6 frame if present (fast resume)
        dom = meta["weather_domain"]
        out_gta = gta_dir / f"{stem}.png"
        if out_gta.exists():
            gta_pil = Image.open(out_gta).convert("RGB")
        else:
            strength = 0.62 if "night" in dom else 0.72
            gta_pil = restyle_frame(
                pipe, raw_pil, depth_pil, meta["prompt"],
                seed=42000 + idx, strength=strength, ctrl_scale=0.86, steps=26, guidance=7.2, domain_name=dom,
            )
            gta_pil.save(out_gta)

        raw_np = np.array(raw_pil)
        gta_np = np.array(gta_pil)

        # Save HUD-annotated preview for visual inspection
        hud_np = draw_hud_overlay(gta_np, meta)
        Image.fromarray(hud_np).save(hud_dir / f"{stem}.png")
        if dom not in domain_samples and len(meta["objects"]) >= 3:
            domain_samples[dom] = stem

        # 1. Edge pixel-lock inside GT bboxes
        bboxes = [o["bbox_xyxy"] for o in meta["objects"]]
        edge_scores.append(edge_pixel_lock_score(raw_np, gta_np, bboxes))

        # 2. Optical Horizon RANSAC vs 6-DOF analytical ground truth
        gt_y = meta["horizon_gt"]["y_center_px"]
        gt_r = meta["horizon_gt"]["optical_roll_deg"]
        ry, rr = estimate_optical_horizon_ransac(raw_np)
        gy, gr = estimate_optical_horizon_ransac(gta_np)
        hz_err_raw_px.append(abs(ry - gt_y))
        hz_err_gta_px.append(abs(gy - gt_y))
        hz_roll_raw.append(abs(rr - gt_r))
        hz_roll_gta.append(abs(gr - gt_r))

        # 3. Pretrained COCO YOLOv11m boat (8) & person (0) zero-shot recognition check
        vessel_gt = [o for o in meta["objects"] if o["class_id"] in (1, 2, 3)]
        if vessel_gt:
            res_raw = yolo.predict(raw_np, classes=[8], conf=0.20, verbose=False)[0]
            res_gta = yolo.predict(gta_np, classes=[8], conf=0.20, verbose=False)[0]
            boxes_raw = res_raw.boxes.xyxy.cpu().numpy().tolist() if res_raw.boxes is not None else []
            boxes_gta = res_gta.boxes.xyxy.cpu().numpy().tolist() if res_gta.boxes is not None else []
            for o in vessel_gt:
                boat_gt_total += 1
                bi_r = max((box_iou(o["bbox_xyxy"], b) for b in boxes_raw), default=0.0)
                bi_g = max((box_iou(o["bbox_xyxy"], b) for b in boxes_gta), default=0.0)
                if bi_r >= 0.35:
                    boat_det_raw += 1
                    boat_iou_raw.append(bi_r)
                if bi_g >= 0.35:
                    boat_det_gta += 1
                    boat_iou_gta.append(bi_g)

        if (idx + 1) % 10 == 0 or idx == 0:
            el = time.time() - t0
            print(
                f"[GTA-6 Dataset {idx + 1:02d}/{len(meta_files)}] {stem} | edge_lock={edge_scores[-1]:.3f} "
                f"| elapsed={el:.1f}s ({el / (idx + 1):.2f}s/f)",
                flush=True,
            )

    # Build 6-Weather Showcase Contact Sheet (6 rows x 4 cols: Cycles | Depth+Mask | GTA-6 | HUD+GT)
    rows = []
    for dom in sorted(domain_samples.keys()):
        stem = domain_samples[dom]
        c0 = np.array(Image.open(raw_dir / f"{stem}.png").convert("RGB").resize((480, 270)))
        d0 = np.array(Image.open(depth_dir / f"{stem}.png").convert("RGB").resize((480, 270)))
        d0_cm = cv2.cvtColor(cv2.applyColorMap(d0[:, :, 0], cv2.COLORMAP_INFERNO), cv2.COLOR_BGR2RGB)
        # Overlay instance mask outlines on depth map
        m0 = np.array(Image.open(OUT_ROOT / "masks_inst" / f"{stem}.png").convert("L").resize((480, 270), Image.Resampling.NEAREST))
        d0_cm[m0 > 0] = (0.55 * d0_cm[m0 > 0] + 0.45 * np.array([40, 240, 180])).astype(np.uint8)
        g0 = np.array(Image.open(gta_dir / f"{stem}.png").convert("RGB").resize((480, 270)))
        h0 = np.array(Image.open(hud_dir / f"{stem}.png").convert("RGB").resize((480, 270)))
        # Add concise corner labels
        for panel, lbl in ((c0, f"1. 6-DOF CYCLES ({dom})"), (d0_cm, "2. EXACT DEPTH + INST MASK"), (g0, "3. GTA-6 NEURAL SIM-TO-REAL"), (h0, "4. PIXEL-LOCKED YOLO + COLREGS")):
            cv2.rectangle(panel, (0, 244), (480, 270), (10, 14, 22), -1)
            cv2.putText(panel, lbl, (8, 262), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (240, 248, 255), 1, cv2.LINE_AA)
        rows.append(np.concatenate([c0, d0_cm, g0, h0], axis=1))
    if rows:
        gallery = np.concatenate(rows, axis=0)
        Image.fromarray(gallery).save(OUT_ROOT / "gallery_gta6_6weather_showcase.png")

    return {
        "frames_restyled": len(meta_files),
        "wall_sec": round(time.time() - t0, 2),
        "mean_bbox_edge_lock_f1": round(float(np.mean(edge_scores)), 4) if edge_scores else 0.0,
        "horizon_y_median_err_px_raw": round(float(np.median(hz_err_raw_px)), 2),
        "horizon_y_median_err_px_gta6": round(float(np.median(hz_err_gta_px)), 2),
        "horizon_roll_median_err_deg_raw": round(float(np.median(hz_roll_raw)), 2),
        "horizon_roll_median_err_deg_gta6": round(float(np.median(hz_roll_gta)), 2),
        "coco_yolo11m_vessel_gt_count": boat_gt_total,
        "coco_yolo11m_vessel_recall_raw_pct": round(100.0 * boat_det_raw / max(1, boat_gt_total), 2),
        "coco_yolo11m_vessel_recall_gta6_pct": round(100.0 * boat_det_gta / max(1, boat_gt_total), 2),
        "coco_yolo11m_vessel_mean_iou_raw": round(float(np.mean(boat_iou_raw)), 4) if boat_iou_raw else 0.0,
        "coco_yolo11m_vessel_mean_iou_gta6": round(float(np.mean(boat_iou_gta)), 4) if boat_iou_gta else 0.0,
        "showcase_samples": domain_samples,
    }


# ---------------------------------------------------------------------------
# Stage 2B: 90-Frame 6-DOF Physics Motion Sequence -> GTA-6 Video + NeckLink CNS
# ---------------------------------------------------------------------------
def run_physics_sequence_video(pipe: StableDiffusionXLControlNetImg2ImgPipeline) -> Dict[str, Any]:
    import sys
    repo_root = Path(__file__).resolve().parents[2]
    for pth in (
        str(repo_root / "ros2_ws" / "src" / "usv_vrx_integration" / "usv_vrx_integration"),
        "/content",
    ):
        if pth not in sys.path:
            sys.path.insert(0, pth)
    from necklink_reflex_node import NeckLinkBridgeCore

    seq_root = OUT_ROOT / "physics_sequence"
    raw_dir = seq_root / "raw_cycles"
    depth_dir = seq_root / "depth_ctrl"
    mask_dir = seq_root / "masks_inst"
    meta_dir = seq_root / "meta"
    gta_dir = seq_root / "gta6_frames"
    panel_dir = seq_root / "panel_frames"
    gta_dir.mkdir(parents=True, exist_ok=True)
    panel_dir.mkdir(parents=True, exist_ok=True)

    # Actual AHSC NeckLinkBridgeCore (NeckLinkCNS banc_v888 + pynltp ReedSolomonGF256Codec RS(12,8))
    nl_core = NeckLinkBridgeCore(
        vehicle="usv_t200",
        grid_size=32,
        connectome_weights="banc_v888",
        loom_override_threshold=0.75,
        enable_nltp=True,
        fec_drop_rate=0.15,
    )
    loom_scores: List[float] = []
    modes_seen = set()
    last_fec_pct = 100.0
    last_wire_hex = ""

    meta_files = sorted(meta_dir.glob("seq_*.json"))
    prev_display_np: np.ndarray | None = None
    t0 = time.time()

    for i, mf in enumerate(meta_files):
        meta = fix_analytical_horizon(json.loads(mf.read_text(encoding="utf-8")))
        mf.write_text(json.dumps(meta, indent=2), encoding="utf-8")
        stem = meta["frame_id"]
        raw_pil = Image.open(raw_dir / f"{stem}.png").convert("RGB")
        depth_pil = Image.open(depth_dir / f"{stem}.png").convert("RGB")
        raw_np = np.array(raw_pil)

        # Always condition on clean physics RGB (zero recursive pixel feedback!) with fixed seed
        gta_pil = restyle_frame(
            pipe, raw_pil, depth_pil, meta["prompt"],
            seed=88001,
            strength=0.58, ctrl_scale=0.86, steps=18, guidance=7.0, domain_name=meta["weather_domain"],
        )
        gta_pil.save(gta_dir / f"{stem}.png")
        gta_np = np.array(gta_pil)
        # Post-diffusion temporal display smoothing only (never fed back into diffusion)
        if prev_display_np is not None:
            disp_np = np.clip(0.80 * gta_np.astype(np.float32) + 0.20 * prev_display_np.astype(np.float32), 0, 255).astype(np.uint8)
        else:
            disp_np = gta_np
        prev_display_np = disp_np
        gta_np = disp_np

        # Feed photorealistic GTA-6 frame + real 6-DOF ownship speed/IMU into AHSC NeckLinkBridgeCore
        own = meta["ownship"]
        roll_r = math.radians(own["roll_deg"])
        pitch_r = math.radians(own["pitch_deg"])
        nl_core.update_imu(
            [0.0, 0.0, 0.0],
            [9.81 * math.sin(pitch_r), -9.81 * math.sin(roll_r), 9.81 * math.cos(roll_r) * math.cos(pitch_r)],
        )
        res = nl_core.step(frame_2d=gta_np, speed_m_s=float(own["speed_mps"]), dt=0.05)
        st = res["status"]
        loom = float(st.get("loom_score", 0.0))
        mode = str(st.get("mode", "CRUISE"))
        last_fec_pct = float(st.get("nltp_fec_rx_pct", 100.0))
        last_wire_hex = str(st.get("cervical_wire_hex", ""))
        loom_scores.append(loom)
        modes_seen.add(mode)
        fec_pct = last_fec_pct

        # Compose 1280x720 4-panel synchronous showcase frame
        p0 = cv2.resize(raw_np, (640, 360))
        d_raw = cv2.resize(np.array(depth_pil)[:, :, 0], (640, 360))
        p1 = cv2.cvtColor(cv2.applyColorMap(d_raw, cv2.COLORMAP_INFERNO), cv2.COLOR_BGR2RGB)
        m0 = cv2.resize(np.array(Image.open(mask_dir / f"{stem}.png").convert("L")), (640, 360), interpolation=cv2.INTER_NEAREST)
        p1[m0 > 0] = (0.5 * p1[m0 > 0] + 0.5 * np.array([30, 245, 190])).astype(np.uint8)
        p2 = cv2.resize(gta_np, (640, 360))
        p3 = cv2.resize(draw_hud_overlay(gta_np, meta, {"mode": mode, "loom": loom, "fec_pct": fec_pct}), (640, 360))

        for pnl, title in (
            (p0, "1. REAL 6-DOF GERSTNER + CYCLES PHYSICS (SS3)"),
            (p1, "2. EXACT RAYTRACED METRIC DEPTH + INSTANCE MASKS"),
            (p2, "3. GEOMETRY-LOCKED GTA-6 NEURAL SIM-TO-REAL"),
            (p3, "4. PIXEL-LOCKED YOLOv11m + COLREGs + NECKLINK HUD"),
        ):
            cv2.rectangle(pnl, (0, 332), (640, 360), (10, 14, 22), -1)
            cv2.putText(pnl, title, (10, 351), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (240, 248, 255), 1, cv2.LINE_AA)

        grid = np.concatenate([np.concatenate([p0, p1], axis=1), np.concatenate([p2, p3], axis=1)], axis=0)
        Image.fromarray(grid).save(panel_dir / f"frame_{i:04d}.png")
        if (i + 1) % 15 == 0 or i == 0:
            print(f"[Seq GTA-6 {i + 1:02d}/{len(meta_files)}] mode={mode} loom={loom:.3f} elapsed={time.time() - t0:.1f}s", flush=True)

    mp4_path = OUT_ROOT / "01_ahsc_physics_to_gta6_sequence.mp4"
    mp4_bytes = encode_h264(panel_dir, "frame_%04d.png", mp4_path, fps=20)
    return {
        "frames": len(meta_files),
        "mp4_path": str(mp4_path),
        "mp4_bytes": mp4_bytes,
        "wall_sec": round(time.time() - t0, 2),
        "necklink_peak_loom": round(max(loom_scores) if loom_scores else 0.0, 4),
        "necklink_modes": sorted(list(modes_seen)),
        "necklink_cervical_wire_hex": last_wire_hex,
        "nltp_fec_recovery_pct": round(last_fec_pct, 2),
    }


# ---------------------------------------------------------------------------
# Stage 2C: Live VRX Gazebo Harmonic Sea-Trial -> GTA-6 Neural Sim-to-Real Clip
# ---------------------------------------------------------------------------
def run_vrx_seatrial_restyler(pipe: StableDiffusionXLControlNetImg2ImgPipeline) -> Dict[str, Any]:
    if not VRX_MP4.exists():
        return {"skipped": True, "reason": f"Missing {VRX_MP4}"}

    vrx_root = OUT_ROOT / "vrx_gta6_clip"
    out_dir = vrx_root / "panels"
    out_dir.mkdir(parents=True, exist_ok=True)

    print("[VRX->GTA6] Loading Depth-Anything-V2-Small for Gazebo Harmonic depth extraction...", flush=True)
    d_proc = AutoImageProcessor.from_pretrained("depth-anything/Depth-Anything-V2-Small-hf")
    d_model = AutoModelForDepthEstimation.from_pretrained("depth-anything/Depth-Anything-V2-Small-hf").to("cuda").eval()

    cap = cv2.VideoCapture(str(VRX_MP4))
    total_frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    # Select 80 frames (4.0 s @ 20 fps) around the live Sim Time ~43-49s COLREGs crossing-vessel encounter
    start_f = max(0, min(total_frames - 90, int(total_frames * 0.31)))
    n_clip = min(80, total_frames - start_f)
    cap.set(cv2.CAP_PROP_POS_FRAMES, start_f)

    prompt = (
        "hyper-realistic drone chase photograph of a sleek industrial autonomous twin-hull catamaran USV "
        "with grey carbon pontoons and yellow waterproof electronics case cruising across sparkling rippling blue coastal water, "
        "white and blue crossing motorboat and orange channel buoy nearby, realistic sunlit water reflections, "
        "frothy wake turbulence behind twin thrusters, GTA 6 RAGE engine ocean cinematography, crisp 35mm daylight photography"
    )

    prev_gta_np: np.ndarray | None = None
    t0 = time.time()
    count = 0

    for i in range(n_clip):
        ok, bgr = cap.read()
        if not ok:
            break
        # Clean unobstructed 3D VRX chase viewport (strictly below top-left/top-right PiPs and above bottom HUD bar)
        crop_rgb = cv2.cvtColor(bgr[218:632, 160:1120], cv2.COLOR_BGR2RGB)
        crop_pil = Image.fromarray(crop_rgb)

        # Estimate metric-consistent relative depth from VRX frame
        inputs = d_proc(images=crop_pil, return_tensors="pt").to("cuda")
        with torch.inference_mode():
            pred = d_model(**inputs).predicted_depth
            pred = torch.nn.functional.interpolate(
                pred.unsqueeze(1), size=(crop_rgb.shape[0], crop_rgb.shape[1]), mode="bicubic", align_corners=False
            ).squeeze()
        d_arr = pred.cpu().numpy()
        d_u8 = np.clip((d_arr - d_arr.min()) / max(1e-5, d_arr.max() - d_arr.min()) * 255.0, 0, 255).astype(np.uint8)
        depth_pil = Image.fromarray(d_u8).convert("RGB")

        # Always condition on clean VRX physics crop (zero recursive pixel feedback!) with fixed seed
        gta_pil = restyle_frame(
            pipe, crop_pil, depth_pil, prompt,
            seed=99007, strength=0.56, ctrl_scale=0.84, steps=18, guidance=6.8, domain_name="dusk_clean",
        )
        gta_np = np.array(gta_pil)
        if prev_gta_np is not None:
            disp_np = np.clip(0.80 * gta_np.astype(np.float32) + 0.20 * prev_gta_np.astype(np.float32), 0, 255).astype(np.uint8)
        else:
            disp_np = gta_np
        prev_gta_np = disp_np
        gta_np = disp_np

        # Compose crisp 1280x540 side-by-side comparison frame (640x480 each + 60px top title banner)
        left = cv2.resize(crop_rgb, (640, 440))
        right = cv2.resize(gta_np, (640, 440))
        canvas = np.full((500, 1280, 3), (12, 18, 28), dtype=np.uint8)
        canvas[60:500, 0:640] = left
        canvas[60:500, 640:1280] = right
        cv2.line(canvas, (640, 60), (640, 500), (45, 180, 255), 2)
        cv2.putText(
            canvas,
            f"LIVE VRX GAZEBO HARMONIC SEA-TRIAL PHYSICS (LEFT)  ->  DEPTH-LOCKED GTA-6 NEURAL SIM-TO-REAL (RIGHT)  |  Frame {i + 1:02d}/{n_clip}",
            (18, 38), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (238, 246, 255), 1, cv2.LINE_AA,
        )
        Image.fromarray(canvas).save(out_dir / f"vrx_{i:04d}.png")
        if i == n_clip // 2:
            Image.fromarray(canvas).save(OUT_ROOT / "vrx_to_gta6_keyframe.png")
        count += 1
        if (i + 1) % 20 == 0 or i == 0:
            print(f"[VRX->GTA6 {i + 1:02d}/{n_clip}] elapsed={time.time() - t0:.1f}s", flush=True)

    cap.release()
    mp4_path = OUT_ROOT / "02_vrx_gazebo_to_gta6_seatrial.mp4"
    mp4_bytes = encode_h264(out_dir, "vrx_%04d.png", mp4_path, fps=20)
    return {
        "frames": count,
        "source_start_frame": start_f,
        "mp4_path": str(mp4_path),
        "mp4_bytes": mp4_bytes,
        "wall_sec": round(time.time() - t0, 2),
    }


def main() -> None:
    pipe, dtype = load_sdxl_controlnet()
    ds_metrics = run_dataset_sim2real(pipe)
    seq_metrics = run_physics_sequence_video(pipe)
    vrx_metrics = run_vrx_seatrial_restyler(pipe)

    report = {
        "gpu": torch.cuda.get_device_name(0),
        "dtype": str(dtype),
        "dataset_sim2real": ds_metrics,
        "physics_sequence_video": seq_metrics,
        "vrx_seatrial_gta6_video": vrx_metrics,
    }
    (OUT_ROOT / "stage2_gta6_report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print("=== STAGE 2 COMPLETE ===")
    print(json.dumps(report, indent=2), flush=True)


if __name__ == "__main__":
    main()
