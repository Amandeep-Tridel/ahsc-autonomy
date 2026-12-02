"""AHSC Marine Computer Vision & Optical COLREGs Risk Evaluation Package."""

from .colregs_risk import (
    COLREGsRiskEvaluator,
    classify_bearing_sector,
    evaluate_frame_risk,
    evaluate_target_risk,
    normalize_bearing,
    resolve_target_category,
)
from .vision import MODEL_SPECS, MarineVisionEngine

__all__ = [
    "COLREGsRiskEvaluator",
    "MODEL_SPECS",
    "MarineVisionEngine",
    "classify_bearing_sector",
    "evaluate_frame_risk",
    "evaluate_target_risk",
    "normalize_bearing",
    "resolve_target_category",
]
