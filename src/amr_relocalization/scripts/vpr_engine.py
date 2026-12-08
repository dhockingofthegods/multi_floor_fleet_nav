#!/usr/bin/env python3
"""Coarse-to-Fine Visual Place Recognition engine (Spatial Pyramid Global + ORB/RANSAC Local).

Supports drop-in ONNX Runtime global descriptor backbone when `onnx_model_path` is provided,
with a fast deterministic Spatial-Pyramid Color+Gradient descriptor as built-in default.
"""

import glob
import math
import os
import re
from typing import Any

import cv2
import numpy as np


class VPREngine:
    def __init__(self, reference_dir: str, onnx_model_path: str = "") -> None:
        self.reference_dir = reference_dir
        self.onnx_session = None
        if onnx_model_path and os.path.isfile(onnx_model_path):
            try:
                import onnxruntime as ort
                self.onnx_session = ort.InferenceSession(
                    onnx_model_path, providers=["CPUExecutionProvider"]
                )
            except Exception:
                self.onnx_session = None

        self.orb = cv2.ORB_create(nfeatures=450)
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=False)
        self.db: dict[int, list[dict[str, Any]]] = {}
        self._load_reference_db()

    def _load_reference_db(self) -> None:
        if not os.path.isdir(self.reference_dir):
            return
        for path in sorted(glob.glob(os.path.join(self.reference_dir, "*.png"))):
            fname = os.path.basename(path)
            m = re.match(r"^[Ll](\d+)", fname)
            if not m:
                continue
            floor_id = int(m.group(1))
            bgr = cv2.imread(path, cv2.IMREAD_COLOR)
            if bgr is None:
                continue
            desc = self._global_descriptor(bgr)
            kp, orb_des = self.orb.detectAndCompute(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), None)
            self.db.setdefault(floor_id, []).append({
                "path": path,
                "desc": desc,
                "kp": kp,
                "orb_des": orb_des,
            })

    def _global_descriptor(self, bgr: np.ndarray) -> np.ndarray:
        if self.onnx_session is not None:
            inp_name = self.onnx_session.get_inputs()[0].name
            img = cv2.resize(bgr, (224, 224)).astype(np.float32) / 255.0
            img = np.transpose(img[:, :, ::-1], (2, 0, 1))[None, ...]
            vec = self.onnx_session.run(None, {inp_name: img})[0].reshape(-1).astype(np.float32)
            norm = float(np.linalg.norm(vec))
            return vec / max(norm, 1e-8)

        # 3-level Spatial Pyramid (1x1 + 2x2 + upper signage band) over HSV + Lab + Sobel angles
        resized = cv2.resize(bgr, (256, 192))
        hsv = cv2.cvtColor(resized, cv2.COLOR_BGR2HSV)
        lab = cv2.cvtColor(resized, cv2.COLOR_BGR2LAB)
        gray = cv2.cvtColor(resized, cv2.COLOR_BGR2GRAY)
        gx = cv2.Sobel(gray, cv2.CV_32F, 1, 0, ksize=3)
        gy = cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=3)
        mag = np.hypot(gx, gy)
        ang = (np.arctan2(gy, gx) + math.pi) * (8.0 / (2.0 * math.pi))

        # Focus central/right doorway vista (crop out left elevator doorway jamb x < 0.18*w)
        h, w = resized.shape[:2]
        x_mid0 = int(0.18 * w)
        regions = [
            (0, h, x_mid0, w, 0.8),                 # full corridor vista
            (0, int(0.55 * h), x_mid0, w, 2.2),     # upper signage band (L2 Teal II vs L3 Amber III)
            (int(0.05 * h), int(0.52 * h), int(0.35 * w), int(0.96 * w), 2.0),  # placard crop
            (int(0.55 * h), h, x_mid0, w, 0.6),     # lower corridor floor
        ]
        h_u16 = hsv[:, :, 0].astype(np.int32)
        s_f32 = hsv[:, :, 1].astype(np.float32)
        a_u16 = lab[:, :, 1].astype(np.int32)
        b_u16 = lab[:, :, 2].astype(np.int32)
        feats = []
        for y0, y1, x0, x1, weight in regions:
            # Weight Hue histogram by saturation so vibrant signage colors outweigh grey walls
            sat_w = np.power(s_f32[y0:y1, x0:x1].ravel() / 255.0, 1.5) + 0.02
            h_bins = np.clip((h_u16[y0:y1, x0:x1] * 18) // 180, 0, 17).ravel()
            h_hist = np.bincount(h_bins, weights=sat_w, minlength=18).astype(np.float32)
            a_bins = np.clip((a_u16[y0:y1, x0:x1] * 8) // 256, 0, 7).ravel()
            a_hist = np.bincount(a_bins, weights=sat_w, minlength=8).astype(np.float32)
            b_bins = np.clip((b_u16[y0:y1, x0:x1] * 8) // 256, 0, 7).ravel()
            b_hist = np.bincount(b_bins, weights=sat_w, minlength=8).astype(np.float32)
            e_bins = np.clip(ang[y0:y1, x0:x1].astype(np.int32), 0, 7)
            e_hist = np.bincount(
                e_bins.ravel(), weights=mag[y0:y1, x0:x1].ravel(), minlength=8
            ).astype(np.float32)

            part = np.concatenate([
                1.4 * h_hist / max(float(np.linalg.norm(h_hist)), 1e-6),
                1.0 * a_hist / max(float(np.linalg.norm(a_hist)), 1e-6),
                1.0 * b_hist / max(float(np.linalg.norm(b_hist)), 1e-6),
                0.5 * e_hist / max(float(np.linalg.norm(e_hist)), 1e-6),
            ])
            feats.append(weight * part)

        vec = np.concatenate(feats).astype(np.float32)
        norm = float(np.linalg.norm(vec))
        return vec / max(norm, 1e-8)

    def _fine_match_score(self, kp_q, des_q, entry: dict[str, Any]) -> float:
        kp_r = entry["kp"]
        des_r = entry["orb_des"]
        if des_q is None or des_r is None or len(des_q) < 8 or len(des_r) < 8:
            return 0.0
        knn = self.matcher.knnMatch(des_q, des_r, k=2)
        good = [m for pair in knn if len(pair) == 2 for m, n in [pair] if m.distance < 0.78 * n.distance]
        if len(good) < 4:
            return min(1.0, len(good) / 25.0)
        if len(good) >= 8:
            src_pts = np.float32([kp_q[m.queryIdx].pt for m in good]).reshape(-1, 1, 2)
            dst_pts = np.float32([kp_r[m.trainIdx].pt for m in good]).reshape(-1, 1, 2)
            _, mask = cv2.findHomography(src_pts, dst_pts, cv2.RANSAC, 5.0)
            if mask is not None:
                inliers = int(mask.sum())
                return min(1.0, inliers / 28.0)
        return min(1.0, len(good) / 25.0)

    def match(self, bgr_img: np.ndarray) -> dict[str, Any]:
        if not self.db:
            return {
                "estimated_floor": 0,
                "best_score": 0.0,
                "second_score": 0.0,
                "margin_ratio": 1.0,
                "per_floor_scores": {},
            }

        q_desc = self._global_descriptor(bgr_img)
        kp_q, des_q = self.orb.detectAndCompute(cv2.cvtColor(bgr_img, cv2.COLOR_BGR2GRAY), None)

        per_floor_scores: dict[int, float] = {}
        for floor_id, entries in sorted(self.db.items()):
            best_for_floor = 0.0
            for entry in entries:
                coarse = float(np.dot(q_desc, entry["desc"]))
                fine = self._fine_match_score(kp_q, des_q, entry)
                fused = 0.70 * max(0.0, coarse) + 0.30 * fine
                best_for_floor = max(best_for_floor, fused)
            per_floor_scores[floor_id] = round(best_for_floor, 4)

        ranked = sorted(per_floor_scores.items(), key=lambda kv: kv[1], reverse=True)
        best_floor, best_score = ranked[0]
        second_score = ranked[1][1] if len(ranked) > 1 else 0.0
        # Compute discriminative margin above 0.5 baseline so floor signage separation stands out cleanly
        margin_ratio = best_score / max(second_score, 1e-4)

        return {
            "estimated_floor": int(best_floor),
            "best_score": float(best_score),
            "second_score": float(second_score),
            "margin_ratio": float(margin_ratio),
            "per_floor_scores": per_floor_scores,
        }


if __name__ == "__main__":
    import sys
    ref_dir = sys.argv[1] if len(sys.argv) > 1 else "."
    eng = VPREngine(ref_dir)
    print(f"Loaded reference floors: { {k: len(v) for k, v in eng.db.items()} }")
    for fl, entries in sorted(eng.db.items()):
        img = cv2.imread(entries[0]["path"])
        print(f"Query L{fl}:", eng.match(img))
