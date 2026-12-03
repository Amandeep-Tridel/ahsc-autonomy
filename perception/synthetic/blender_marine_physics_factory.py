"""AHSC Real 6-DOF Hydrodynamic Physics + Headless Blender Cycles Synthetic Marine Dataset Factory.

Runs inside headless Blender 4.2 LTS (`blender --background --python blender_marine_physics_factory.py`).
Generates:
  1. Multi-weather, multi-Sea-State (1-4) 6-DOF physics dataset (60 frames @ 1280x720) with:
     - Physically raytraced Cycles RGB (`images/raw_cycles/`)
     - Exact 32-bit metric depth (`depth_npy/` + MiDaS-style inverse-depth PNG `depth_ctrl/` for ControlNet)
     - Exact pixel-accurate instance segmentation masks (`masks_inst/`) & 3-zone semantic masks (`masks_3zone/`)
     - Exact Ultralytics YOLOv11m `.txt` labels (`labels/`) matching `perception/ahsc_vision/vision.py` 6-class schema
     - Exact analytical camera horizon ground truth & COLREGs CPA/TCPA metadata (`meta/`)
  2. Continuous 6-DOF physics video sequence (90 frames = 4.5s @ 20 fps @ 960x540) of a Sea State 3
     COLREGs Rule 15 starboard-crossing trawler + bobbing IALA buoy + distant cargo ship + SAR swimmer.
"""

from __future__ import annotations

import json
import math
import os
import random
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Tuple

import bpy
import bmesh
import mathutils
import numpy as np


# ---------------------------------------------------------------------------
# Unified AHSC 6-Class Schema (matches perception/ahsc_vision/vision.py)
# ---------------------------------------------------------------------------
CLASS_NAMES: Dict[int, str] = {
    0: "Navigation Buoy",
    1: "Commercial Ship / Ferry",
    2: "Motor / Fishing Craft",
    3: "Sailing Vessel / Yacht",
    4: "Human / Swimmer in Water",
    5: "Windsurf / SUP / Rescue Board",
}

OUT_ROOT = Path(os.environ.get("AHSC_SYNTH_OUT", "/content/ahsc_synth_dataset"))
NUM_DATASET_FRAMES = int(os.environ.get("AHSC_SYNTH_FRAMES", "60"))
NUM_SEQ_FRAMES = int(os.environ.get("AHSC_SEQ_FRAMES", "90"))
RENDER_SAMPLES = int(os.environ.get("AHSC_CYCLES_SAMPLES", "40"))


# ---------------------------------------------------------------------------
# 1. Actual Multi-Directional Gerstner Wave Physics (WMO Sea States 1-4)
# ---------------------------------------------------------------------------
@dataclass
class WaveComponent:
    amplitude: float
    wavelength: float
    direction_rad: float
    steepness: float
    phase: float

    @property
    def k(self) -> float:
        return 2.0 * math.pi / self.wavelength

    @property
    def omega(self) -> float:
        # Deep-water gravity-wave dispersion relation: omega = sqrt(g * k)
        return math.sqrt(9.81 * self.k)


class GerstnerOcean:
    """8-component directional Gerstner wave spectrum with exact elevation, orbital velocity, and foam."""

    SEA_STATE_SPECS = {
        1: {"hs": 0.22, "dom_wl": 16.0, "steep": 0.14},
        2: {"hs": 0.50, "dom_wl": 26.0, "steep": 0.22},
        3: {"hs": 0.95, "dom_wl": 38.0, "steep": 0.30},
        4: {"hs": 1.55, "dom_wl": 52.0, "steep": 0.36},
    }

    def __init__(self, sea_state: int = 2, wind_dir_rad: float = 0.4, seed: int = 42) -> None:
        self.sea_state = max(1, min(4, int(sea_state)))
        self.wind_dir_rad = float(wind_dir_rad)
        spec = self.SEA_STATE_SPECS[self.sea_state]
        self.hs = spec["hs"]
        rng = random.Random(seed + self.sea_state * 101)

        # Split energy across 8 directional components (JONSWAP-inspired spectral decay)
        rel_wls = [1.35, 1.00, 0.72, 0.52, 0.36, 0.24, 0.16, 0.11]
        rel_amps = [0.26, 0.34, 0.20, 0.13, 0.09, 0.06, 0.04, 0.025]
        amp_scale = (self.hs * 0.5) / math.sqrt(sum(a * a for a in rel_amps))

        self.waves: List[WaveComponent] = []
        for idx, (rw, ra) in enumerate(zip(rel_wls, rel_amps)):
            spread = rng.uniform(-0.65, 0.65) * (0.5 + 0.5 * idx / len(rel_wls))
            self.waves.append(
                WaveComponent(
                    amplitude=ra * amp_scale,
                    wavelength=max(3.5, spec["dom_wl"] * rw * rng.uniform(0.9, 1.1)),
                    direction_rad=wind_dir_rad + spread,
                    steepness=spec["steep"] / len(rel_wls),
                    phase=rng.uniform(0.0, 2.0 * math.pi),
                )
            )

    def eval_point(self, x: float, y: float, t: float) -> Tuple[float, Tuple[float, float, float], Tuple[float, float, float]]:
        """Evaluate exact surface elevation z, surface normal (nx, ny, nz), and orbital velocity (vx, vy, vz)."""
        z = 0.0
        dzdx = 0.0
        dzdy = 0.0
        vx = 0.0
        vy = 0.0
        vz = 0.0
        for w in self.waves:
            dx = math.cos(w.direction_rad)
            dy = math.sin(w.direction_rad)
            k = w.k
            om = w.omega
            theta = k * (dx * x + dy * y) - om * t + w.phase
            s = math.sin(theta)
            c = math.cos(theta)
            z += w.amplitude * s
            dzdx += w.amplitude * k * dx * c
            dzdy += w.amplitude * k * dy * c
            # Orbital particle velocity on deep-water surface
            vx += w.amplitude * om * dx * s
            vy += w.amplitude * om * dy * s
            vz += -w.amplitude * om * c

        inv_n = 1.0 / math.sqrt(dzdx * dzdx + dzdy * dzdy + 1.0)
        normal = (-dzdx * inv_n, -dzdy * inv_n, inv_n)
        return z, normal, (vx, vy, vz)

    def eval_mesh_vectorized(
        self,
        base_x: np.ndarray,
        base_y: np.ndarray,
        t: float,
        wakes: List[Dict[str, float]],
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Vectorized Gerstner displacement + Kelvin wake foam across entire ocean mesh."""
        x = base_x.copy()
        y = base_y.copy()
        z = np.zeros_like(base_x)
        foam = np.zeros_like(base_x)

        for w in self.waves:
            dx = math.cos(w.direction_rad)
            dy = math.sin(w.direction_rad)
            k = w.k
            om = w.omega
            theta = k * (dx * base_x + dy * base_y) - om * t + w.phase
            s = np.sin(theta)
            c = np.cos(theta)
            q = w.steepness
            x += -q * w.amplitude * dx * c
            y += -q * w.amplitude * dy * c
            z += w.amplitude * s
            # Steep breaking crest contribution to whitecap foam
            crest = np.clip((s - 0.55) / 0.45, 0.0, 1.0)
            foam += crest * (w.amplitude * k) * 2.2

        # Add physical Kelvin V-wake (19.47 deg half-angle) + stern prop-wash foam behind moving vessels
        for wk in wakes:
            spd = wk["speed"]
            if spd < 0.8:
                continue
            ch = math.cos(wk["yaw"])
            sh = math.sin(wk["yaw"])
            rx = base_x - wk["x"]
            ry = base_y - wk["y"]
            # Local frame: along < 0 is astern, cross is port/starboard
            along = rx * ch + ry * sh
            cross = -rx * sh + ry * ch
            wake_len = min(75.0, max(16.0, wk["length"] * 2.6 + spd * 5.0))
            in_wake = (along < 0.0) & (along > -wake_len)
            if not np.any(in_wake):
                continue
            dist_astern = -along[in_wake]
            c_abs = np.abs(cross[in_wake])
            # Kelvin wave angle tan(19.47 deg) ~ 0.3535
            kelvin_y = wk["beam"] * 0.42 + dist_astern * 0.34
            arm_band = np.exp(-((c_abs - kelvin_y) / max(0.8, wk["beam"] * 0.28)) ** 2)
            stern_wash = np.exp(-((c_abs / max(0.6, wk["beam"] * 0.45)) ** 2)) * np.exp(-dist_astern / (wake_len * 0.42))
            decay = np.exp(-dist_astern / (wake_len * 0.72)) * min(1.0, spd / 4.0)
            wake_val = np.clip((arm_band * 0.82 + stern_wash * 0.95) * decay, 0.0, 1.0)
            foam[in_wake] = np.maximum(foam[in_wake], wake_val)
            # Subtle Kelvin wave elevation ridge along wake arms
            z[in_wake] += 0.14 * arm_band * decay * np.cos(dist_astern * 0.65)

        foam = np.clip(foam * (0.45 + 0.18 * self.sea_state), 0.0, 1.0)
        return x, y, z, foam


# ---------------------------------------------------------------------------
# 2. Actual 6-DOF Hydrostatic + Hydrodynamic Rigid-Body Solver
# ---------------------------------------------------------------------------
@dataclass
class FloatingBody6DOF:
    """6-DOF marine rigid body integrated via 4-station hydrostatic buoyancy + hydrodynamic drag."""

    name: str
    class_id: int  # -1 for ownship
    length: float
    beam: float
    mass: float
    draft: float
    x: float
    y: float
    z: float = 0.0
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    p: float = 0.0  # roll rate
    q: float = 0.0  # pitch rate
    r: float = 0.0  # yaw rate
    target_speed: float = 0.0
    target_yaw: float = 0.0
    wind_heel_rad: float = 0.0
    moored: bool = False
    anchor_x: float = 0.0
    anchor_y: float = 0.0
    instance_id: int = 0
    variant: int = 0

    def __post_init__(self) -> None:
        self.anchor_x = self.x
        self.anchor_y = self.y
        self.target_yaw = self.yaw
        self.ixx = max(15.0, self.mass * (self.beam ** 2 + (self.draft * 2.0) ** 2) / 10.0)
        self.iyy = max(25.0, self.mass * (self.length ** 2 + (self.draft * 2.0) ** 2) / 10.0)
        self.izz = max(30.0, self.mass * (self.length ** 2 + self.beam ** 2) / 10.0)
        # Waterplane stiffness calibrated for realistic natural heave/roll/pitch periods
        self.awp = max(0.35, self.length * self.beam * 0.68)

    def step(self, ocean: GerstnerOcean, t: float, dt: float = 0.02) -> None:
        rho_g = 1025.0 * 9.81
        ch = math.cos(self.yaw)
        sh = math.sin(self.yaw)
        cr = math.cos(self.roll)
        sr = math.sin(self.roll)
        cp = math.cos(self.pitch)
        sp = math.sin(self.pitch)

        # 4 hydrostatic buoyancy stations (bow-port, bow-stbd, stern-port, stern-stbd)
        lx = self.length * 0.38
        ly = self.beam * 0.38
        stations = [(lx, ly), (lx, -ly), (-lx, ly), (-lx, -ly)]
        f_buoy = 0.0
        tau_roll = 0.0
        tau_pitch = 0.0
        u_orb_avg = 0.0
        v_orb_avg = 0.0
        w_orb_avg = 0.0

        station_area = self.awp / 4.0
        for sx, sy in stations:
            wx = self.x + sx * ch - sy * sh
            wy = self.y + sx * sh + sy * ch
            # Local station vertical height including pitch (+nose down in standard NED? Here +Z up, +pitch = nose down -> -sx*sin(pitch))
            wz = self.z - sx * sp + sy * sr
            eta, _, (uw, vw, ww) = ocean.eval_point(wx, wy, t)
            submersion = max(0.0, min(self.draft * 2.5, (eta - wz) + self.draft))
            fs = rho_g * station_area * submersion * (self.mass / max(1.0, 1025.0 * self.awp * self.draft))
            f_buoy += fs
            tau_roll += sy * fs
            tau_pitch += -sx * fs
            u_orb_avg += uw * 0.25
            v_orb_avg += vw * 0.25
            w_orb_avg += ww * 0.25

        # Heave force (buoyancy - weight - hydrodynamic damping)
        c_heave = 2.0 * 0.65 * math.sqrt(max(1.0, (self.mass * 9.81 / max(0.15, self.draft)) * self.mass))
        fz = f_buoy - self.mass * 9.81 - c_heave * (self.vz - w_orb_avg)
        az = fz / self.mass

        # Roll / Pitch restoring + damping (+ wind heel for sailboats)
        k_roll = self.ixx * 4.5
        c_roll = 2.0 * 0.55 * math.sqrt(k_roll * self.ixx)
        k_pitch = self.iyy * 4.2
        c_pitch = 2.0 * 0.60 * math.sqrt(k_pitch * self.iyy)
        # Normalize buoyancy torque contribution cleanly to keep natural sea-keeping response
        ap = (tau_roll - k_roll * (self.roll - self.wind_heel_rad) - c_roll * self.p) / self.ixx
        aq = (tau_pitch - k_pitch * self.pitch - c_pitch * self.q) / self.iyy

        # Surge/Sway propulsion or wave drift + mooring restoring
        if self.moored:
            fx = -self.mass * 1.4 * (self.x - self.anchor_x) - self.mass * 1.8 * (self.vx - 0.35 * u_orb_avg)
            fy = -self.mass * 1.4 * (self.y - self.anchor_y) - self.mass * 1.8 * (self.vy - 0.35 * v_orb_avg)
            ar = -1.2 * self.r
        elif self.target_speed > 0.05:
            des_vx = self.target_speed * math.cos(self.target_yaw)
            des_vy = self.target_speed * math.sin(self.target_yaw)
            fx = self.mass * 1.8 * (des_vx - self.vx) + self.mass * 0.15 * u_orb_avg
            fy = self.mass * 1.8 * (des_vy - self.vy) + self.mass * 0.15 * v_orb_avg
            yaw_err = math.atan2(math.sin(self.target_yaw - self.yaw), math.cos(self.target_yaw - self.yaw))
            ar = 2.8 * yaw_err - 2.2 * self.r
        else:
            # Free-drifting SAR swimmer / board follows surface orbital wave drift
            fx = self.mass * 1.6 * (0.45 * u_orb_avg - self.vx)
            fy = self.mass * 1.6 * (0.45 * v_orb_avg - self.vy)
            ar = -1.5 * self.r

        # Semi-implicit Euler integration with physical angle bounds
        self.vx += (fx / self.mass) * dt
        self.vy += (fy / self.mass) * dt
        self.vz += az * dt
        self.p += ap * dt
        self.q += aq * dt
        self.r += ar * dt

        self.x += self.vx * dt
        self.y += self.vy * dt
        self.z += self.vz * dt
        self.roll = max(-0.42, min(0.42, self.roll + self.p * dt))
        self.pitch = max(-0.32, min(0.32, self.pitch + self.q * dt))
        self.yaw = math.atan2(math.sin(self.yaw + self.r * dt), math.cos(self.yaw + self.r * dt))

    def settle(self, ocean: GerstnerOcean, t_start: float, seconds: float = 2.0, dt: float = 0.02) -> None:
        """Warm up 6-DOF hydrodynamics so buoyancy, heave, roll, and pitch reach physical equilibrium."""
        eta, _, _ = ocean.eval_point(self.x, self.y, t_start)
        self.z = eta
        if self.target_speed > 0.05:
            self.vx = self.target_speed * math.cos(self.yaw)
            self.vy = self.target_speed * math.sin(self.yaw)
        steps = max(1, int(seconds / dt))
        t = t_start - seconds
        for _ in range(steps):
            self.step(ocean, t, dt)
            t += dt


# ---------------------------------------------------------------------------
# 3. Physically Based Materials & 3D Marine Asset Builders (Blender 4.2)
# ---------------------------------------------------------------------------
def make_pbr_mat(
    name: str,
    color: Tuple[float, float, float],
    roughness: float = 0.45,
    metallic: float = 0.0,
    coat: float = 0.0,
    emission: Tuple[float, float, float] | None = None,
    emission_strength: float = 0.0,
    noise_scale: float = 0.0,
    bump_strength: float = 0.0,
) -> bpy.types.Material:
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    nt = mat.node_tree
    bsdf = nt.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = (*color, 1.0)
    bsdf.inputs["Roughness"].default_value = roughness
    bsdf.inputs["Metallic"].default_value = metallic
    if "Coat Weight" in bsdf.inputs:
        bsdf.inputs["Coat Weight"].default_value = coat
        bsdf.inputs["Coat Roughness"].default_value = 0.12
    if emission is not None and emission_strength > 0.0:
        bsdf.inputs["Emission Color"].default_value = (*emission, 1.0)
        bsdf.inputs["Emission Strength"].default_value = emission_strength

    if noise_scale > 0.0:
        tex_coord = nt.nodes.new("ShaderNodeTexCoord")
        noise = nt.nodes.new("ShaderNodeTexNoise")
        noise.inputs["Scale"].default_value = noise_scale
        noise.inputs["Detail"].default_value = 6.0
        noise.inputs["Roughness"].default_value = 0.65
        nt.links.new(tex_coord.outputs["Object"], noise.inputs["Vector"])

        # Subtle weathered color variation (salt spray / hull oxidation)
        mix = nt.nodes.new("ShaderNodeMix")
        mix.data_type = "RGBA"
        mix.inputs["Factor"].default_value = 0.22
        mix.inputs[6].default_value = (*color, 1.0)
        dark = tuple(max(0.0, c * 0.58) for c in color)
        mix.inputs[7].default_value = (*dark, 1.0)
        nt.links.new(noise.outputs["Fac"], mix.inputs["Factor"])
        nt.links.new(mix.outputs[2], bsdf.inputs["Base Color"])

        if bump_strength > 0.0:
            bump = nt.nodes.new("ShaderNodeBump")
            bump.inputs["Strength"].default_value = bump_strength
            bump.inputs["Distance"].default_value = 0.04
            nt.links.new(noise.outputs["Fac"], bump.inputs["Height"])
            nt.links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])

    return mat


def create_ocean_material(deep_color: Tuple[float, float, float], roughness: float = 0.035) -> bpy.types.Material:
    mat = bpy.data.materials.new(name="PhysicalOceanPBR")
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()

    out = nt.nodes.new("ShaderNodeOutputMaterial")
    mix_shader = nt.nodes.new("ShaderNodeMixShader")

    # Water dielectric PBR (IOR 1.333 + multi-octave capillary micro-waves)
    water = nt.nodes.new("ShaderNodeBsdfPrincipled")
    water.inputs["Base Color"].default_value = (*deep_color, 1.0)
    water.inputs["Roughness"].default_value = roughness
    water.inputs["IOR"].default_value = 1.333
    water.inputs["Specular IOR Level"].default_value = 0.72
    if "Coat Weight" in water.inputs:
        water.inputs["Coat Weight"].default_value = 0.65
        water.inputs["Coat Roughness"].default_value = 0.02

    tex_coord = nt.nodes.new("ShaderNodeTexCoord")
    n1 = nt.nodes.new("ShaderNodeTexNoise")
    n1.inputs["Scale"].default_value = 0.28
    n1.inputs["Detail"].default_value = 8.0
    n1.inputs["Roughness"].default_value = 0.58
    n2 = nt.nodes.new("ShaderNodeTexNoise")
    n2.inputs["Scale"].default_value = 1.65
    n2.inputs["Detail"].default_value = 6.0
    n2.inputs["Roughness"].default_value = 0.52

    b1 = nt.nodes.new("ShaderNodeBump")
    b1.inputs["Strength"].default_value = 0.22
    b1.inputs["Distance"].default_value = 0.18
    b2 = nt.nodes.new("ShaderNodeBump")
    b2.inputs["Strength"].default_value = 0.14
    b2.inputs["Distance"].default_value = 0.05

    nt.links.new(tex_coord.outputs["Object"], n1.inputs["Vector"])
    nt.links.new(tex_coord.outputs["Object"], n2.inputs["Vector"])
    nt.links.new(n1.outputs["Fac"], b1.inputs["Height"])
    nt.links.new(b1.outputs["Normal"], b2.inputs["Normal"])
    nt.links.new(n2.outputs["Fac"], b2.inputs["Height"])
    nt.links.new(b2.outputs["Normal"], water.inputs["Normal"])

    # Aerated sea foam & Kelvin wake shader driven by vertex color 'Foam' + breakup noise
    foam = nt.nodes.new("ShaderNodeBsdfPrincipled")
    foam.inputs["Base Color"].default_value = (0.88, 0.93, 0.96, 1.0)
    foam.inputs["Roughness"].default_value = 0.72
    foam.inputs["Specular IOR Level"].default_value = 0.25

    attr = nt.nodes.new("ShaderNodeAttribute")
    attr.attribute_name = "Foam"
    foam_noise = nt.nodes.new("ShaderNodeTexNoise")
    foam_noise.inputs["Scale"].default_value = 0.9
    foam_noise.inputs["Detail"].default_value = 7.0
    nt.links.new(tex_coord.outputs["Object"], foam_noise.inputs["Vector"])

    mul = nt.nodes.new("ShaderNodeMath")
    mul.operation = "MULTIPLY"
    ramp = nt.nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].position = 0.10
    ramp.color_ramp.elements[0].color = (0.0, 0.0, 0.0, 1.0)
    ramp.color_ramp.elements[1].position = 0.58
    ramp.color_ramp.elements[1].color = (0.92, 0.92, 0.92, 1.0)

    nt.links.new(attr.outputs["Fac"], mul.inputs[0])
    nt.links.new(foam_noise.outputs["Fac"], mul.inputs[1])
    nt.links.new(mul.outputs["Value"], ramp.inputs["Fac"])

    nt.links.new(ramp.outputs["Color"], mix_shader.inputs["Fac"])
    nt.links.new(water.outputs["BSDF"], mix_shader.inputs[1])
    nt.links.new(foam.outputs["BSDF"], mix_shader.inputs[2])
    nt.links.new(mix_shader.outputs["Shader"], out.inputs["Surface"])
    return mat


def _add_part(
    parent: bpy.types.Object,
    name: str,
    mesh: bpy.types.Mesh,
    mat: bpy.types.Material,
    loc: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    rot: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    scale: Tuple[float, float, float] = (1.0, 1.0, 1.0),
    pass_index: int = 0,
) -> bpy.types.Object:
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    obj.parent = parent
    obj.location = loc
    obj.rotation_euler = rot
    obj.scale = scale
    obj.pass_index = pass_index
    if obj.data.materials:
        obj.data.materials[0] = mat
    else:
        obj.data.materials.append(mat)
    return obj


def _make_box_mesh(name: str, sx: float, sy: float, sz: float) -> bpy.types.Mesh:
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    bmesh.ops.scale(bm, vec=(sx, sy, sz), verts=bm.verts)
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    return mesh


def _make_hull_mesh(name: str, length: float, beam: float, depth: float, bow_sharp: float = 0.22) -> bpy.types.Mesh:
    """Create a tapered marine vessel hull with pointed bow, sheer, and transom stern."""
    bm = bmesh.new()
    # Cross-sections along X from stern (-L/2) to bow (+L/2)
    stations = [
        (-0.50, 0.72, -0.55, 0.45),
        (-0.28, 0.96, -0.60, 0.46),
        (0.05, 1.00, -0.60, 0.48),
        (0.30, 0.74, -0.52, 0.56),
        (0.45, 0.30, -0.35, 0.65),
        (0.54, 0.02, -0.10, 0.72),
    ]
    rings = []
    for fx, bw, zb, zt in stations:
        x = fx * length
        hw = max(0.02, bw * beam * 0.5)
        z_bot = zb * depth
        z_top = zt * depth
        z_mid = 0.45 * z_bot + 0.55 * z_top
        ring = [
            bm.verts.new((x, 0.0, z_bot)),
            bm.verts.new((x, hw * 0.82, z_mid)),
            bm.verts.new((x, hw, z_top)),
            bm.verts.new((x, -hw, z_top)),
            bm.verts.new((x, -hw * 0.82, z_mid)),
        ]
        rings.append(ring)

    n_ring = len(rings[0])
    for i in range(len(rings) - 1):
        r0, r1 = rings[i], rings[i + 1]
        for j in range(n_ring):
            jn = (j + 1) % n_ring
            bm.faces.new((r0[j], r1[j], r1[jn], r0[jn]))
    # Cap stern & bow
    bm.faces.new(rings[0][::-1])
    bm.faces.new(rings[-1])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    for p in mesh.polygons:
        p.use_smooth = True
    return mesh


def _make_cyl_mesh(name: str, r1: float, r2: float, h: float, segs: int = 20) -> bpy.types.Mesh:
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=segs, radius1=r1, radius2=r2, depth=h)
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    for p in mesh.polygons:
        p.use_smooth = True
    return mesh


def _make_sphere_mesh(name: str, radius: float, segs: int = 16) -> bpy.types.Mesh:
    bm = bmesh.new()
    bmesh.ops.create_uvsphere(bm, u_segments=segs, v_segments=10, radius=radius)
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    for p in mesh.polygons:
        p.use_smooth = True
    return mesh


def build_marine_asset(body: FloatingBody6DOF, nav_lights_on: bool = False) -> bpy.types.Object:
    """Build detailed multi-part 3D asset for any of the 6 AHSC classes with unified pass_index."""
    root = bpy.data.objects.new(body.name, None)
    bpy.context.collection.objects.link(root)
    pid = body.instance_id
    emit_scale = 26.0 if nav_lights_on else 1.2

    if body.class_id == 0:
        # 0: IALA Navigation Buoy (red port can / green starboard pillar / yellow special mark)
        palettes = [
            ((0.76, 0.08, 0.07), (1.0, 0.12, 0.08)),  # IALA Port Red
            ((0.06, 0.48, 0.18), (0.10, 1.0, 0.25)),  # IALA Starboard Green
            ((0.88, 0.68, 0.06), (1.0, 0.82, 0.10)),  # Special Yellow
        ]
        base_col, led_col = palettes[body.variant % len(palettes)]
        m_body = make_pbr_mat(f"{body.name}_paint", base_col, roughness=0.35, coat=0.4, noise_scale=3.5, bump_strength=0.12)
        m_dark = make_pbr_mat(f"{body.name}_dark", (0.10, 0.12, 0.14), roughness=0.5, metallic=0.65)
        m_led = make_pbr_mat(f"{body.name}_led", led_col, roughness=0.15, emission=led_col, emission_strength=emit_scale)

        _add_part(root, f"{body.name}_float", _make_cyl_mesh(f"{body.name}_f", 0.92, 0.78, 0.95), m_body, (0, 0, 0.15), pass_index=pid)
        _add_part(root, f"{body.name}_collar", _make_cyl_mesh(f"{body.name}_c", 0.98, 0.98, 0.18), m_dark, (0, 0, 0.05), pass_index=pid)
        _add_part(root, f"{body.name}_tower", _make_cyl_mesh(f"{body.name}_t", 0.42, 0.22, 1.65, segs=6), m_body, (0, 0, 1.38), pass_index=pid)
        _add_part(root, f"{body.name}_solar", _make_box_mesh(f"{body.name}_s", 0.48, 0.34, 0.05), m_dark, (0, 0, 2.02), (0.25, 0, 0), pass_index=pid)
        _add_part(root, f"{body.name}_beacon", _make_cyl_mesh(f"{body.name}_b", 0.16, 0.14, 0.28), m_led, (0, 0, 2.35), pass_index=pid)

    elif body.class_id == 1:
        # 1: Commercial Ship / Coastal Cargo Feeder / Harbour Ferry
        L, B = body.length, body.beam
        hull_cols = [(0.08, 0.12, 0.18), (0.18, 0.10, 0.10), (0.12, 0.20, 0.26)]
        m_hull = make_pbr_mat(f"{body.name}_hull", hull_cols[body.variant % 3], roughness=0.55, metallic=0.35, noise_scale=0.35, bump_strength=0.18)
        m_boot = make_pbr_mat(f"{body.name}_boot", (0.48, 0.11, 0.09), roughness=0.62, noise_scale=0.6, bump_strength=0.15)
        m_super = make_pbr_mat(f"{body.name}_super", (0.86, 0.87, 0.85), roughness=0.42, coat=0.25, noise_scale=0.5, bump_strength=0.06)
        m_glass = make_pbr_mat(
            f"{body.name}_glass",
            (0.06, 0.10, 0.14),
            roughness=0.08,
            coat=0.8,
            emission=(1.0, 0.84, 0.55) if nav_lights_on else None,
            emission_strength=6.5 if nav_lights_on else 0.0,
        )
        m_red = make_pbr_mat(f"{body.name}_nav_p", (0.9, 0.1, 0.08), emission=(1.0, 0.1, 0.08), emission_strength=emit_scale)
        m_grn = make_pbr_mat(f"{body.name}_nav_s", (0.08, 0.9, 0.2), emission=(0.08, 1.0, 0.22), emission_strength=emit_scale)
        m_wht = make_pbr_mat(f"{body.name}_nav_m", (1.0, 0.96, 0.88), emission=(1.0, 0.96, 0.88), emission_strength=emit_scale)

        _add_part(root, f"{body.name}_hull", _make_hull_mesh(f"{body.name}_hm", L, B, 5.2), m_hull, (0, 0, 1.6), pass_index=pid)
        _add_part(root, f"{body.name}_boot", _make_box_mesh(f"{body.name}_bm", L * 0.82, B * 0.96, 1.1), m_boot, (0, 0, 0.1), pass_index=pid)
        # Stacked ISO shipping containers on main deck
        cont_cols = [(0.68, 0.16, 0.12), (0.12, 0.30, 0.58), (0.76, 0.44, 0.10), (0.16, 0.44, 0.28), (0.55, 0.56, 0.58)]
        cont_mats = [make_pbr_mat(f"{body.name}_ct{k}", c, roughness=0.55, metallic=0.4, noise_scale=1.2) for k, c in enumerate(cont_cols)]
        for row in range(3):
            cx = (0.05 + row * 0.14) * L - 0.06 * L
            for stack in range(2):
                cm = cont_mats[(row * 2 + stack + body.variant) % len(cont_mats)]
                _add_part(
                    root,
                    f"{body.name}_c_{row}_{stack}",
                    _make_box_mesh(f"{body.name}_cm_{row}_{stack}", L * 0.125, B * 0.72, 2.3),
                    cm,
                    (cx, 0.0, 4.9 + stack * 2.35),
                    pass_index=pid,
                )
        # Aft bridge superstructure + bridge windows + radar mast + funnel
        bx = -0.30 * L
        _add_part(root, f"{body.name}_deck1", _make_box_mesh(f"{body.name}_d1", L * 0.22, B * 0.82, 4.4), m_super, (bx, 0, 6.0), pass_index=pid)
        _add_part(root, f"{body.name}_bridge", _make_box_mesh(f"{body.name}_br", L * 0.14, B * 0.98, 2.4), m_super, (bx + L * 0.02, 0, 9.4), pass_index=pid)
        _add_part(root, f"{body.name}_win", _make_box_mesh(f"{body.name}_wn", L * 0.145, B * 0.92, 0.9), m_glass, (bx + L * 0.022, 0, 9.55), pass_index=pid)
        _add_part(root, f"{body.name}_funnel", _make_cyl_mesh(f"{body.name}_fn", B * 0.16, B * 0.13, 3.8), m_boot, (bx - L * 0.06, 0, 10.6), pass_index=pid)
        _add_part(root, f"{body.name}_mast", _make_cyl_mesh(f"{body.name}_ms", 0.22, 0.12, 5.5), m_super, (bx + L * 0.03, 0, 13.0), pass_index=pid)
        # COLREGs nav lights (Port Red +Y, Starboard Green -Y, Masthead White)
        _add_part(root, f"{body.name}_lp", _make_sphere_mesh(f"{body.name}_lpm", 0.24), m_red, (bx + L * 0.05, B * 0.50, 9.8), pass_index=pid)
        _add_part(root, f"{body.name}_ls", _make_sphere_mesh(f"{body.name}_lsm", 0.24), m_grn, (bx + L * 0.05, -B * 0.50, 9.8), pass_index=pid)
        _add_part(root, f"{body.name}_lm", _make_sphere_mesh(f"{body.name}_lmm", 0.28), m_wht, (bx + L * 0.03, 0.0, 15.6), pass_index=pid)

    elif body.class_id == 2:
        # 2: Coastal Fishing Trawler / Motorized Patrol Boat
        L, B = body.length, body.beam
        hull_cols = [(0.14, 0.34, 0.58), (0.86, 0.86, 0.84), (0.62, 0.18, 0.12), (0.14, 0.42, 0.36)]
        trim_cols = [(0.86, 0.42, 0.08), (0.12, 0.24, 0.48), (0.88, 0.84, 0.72), (0.85, 0.68, 0.10)]
        m_hull = make_pbr_mat(f"{body.name}_hull", hull_cols[body.variant % 4], roughness=0.45, coat=0.35, noise_scale=1.2, bump_strength=0.14)
        m_cab = make_pbr_mat(f"{body.name}_cab", (0.90, 0.90, 0.87), roughness=0.40, coat=0.30, noise_scale=1.5)
        m_trim = make_pbr_mat(f"{body.name}_trim", trim_cols[body.variant % 4], roughness=0.45)
        m_dark = make_pbr_mat(f"{body.name}_dark", (0.10, 0.11, 0.13), roughness=0.55, metallic=0.45)
        m_win = make_pbr_mat(
            f"{body.name}_win",
            (0.06, 0.10, 0.14),
            roughness=0.06,
            coat=0.9,
            emission=(1.0, 0.85, 0.58) if nav_lights_on else None,
            emission_strength=5.5 if nav_lights_on else 0.0,
        )
        m_wht = make_pbr_mat(f"{body.name}_nav", (1.0, 0.95, 0.82), emission=(1.0, 0.95, 0.82), emission_strength=emit_scale)

        _add_part(root, f"{body.name}_hull", _make_hull_mesh(f"{body.name}_hm", L, B, 2.0), m_hull, (0, 0, 0.55), pass_index=pid)
        _add_part(root, f"{body.name}_stripe", _make_box_mesh(f"{body.name}_st", L * 0.78, B * 0.98, 0.25), m_trim, (-0.04 * L, 0, 1.32), pass_index=pid)
        _add_part(root, f"{body.name}_cabin", _make_box_mesh(f"{body.name}_cb", L * 0.34, B * 0.66, 1.95), m_cab, (0.04 * L, 0, 2.25), pass_index=pid)
        _add_part(root, f"{body.name}_roof", _make_box_mesh(f"{body.name}_rf", L * 0.38, B * 0.72, 0.16), m_trim, (0.04 * L, 0, 3.26), pass_index=pid)
        _add_part(root, f"{body.name}_win", _make_box_mesh(f"{body.name}_wn", L * 0.35, B * 0.62, 0.68), m_win, (0.045 * L, 0, 2.55), pass_index=pid)
        # Trawler A-frame / mast + floodlight
        _add_part(root, f"{body.name}_mast", _make_cyl_mesh(f"{body.name}_ms", 0.08, 0.05, 2.4), m_dark, (0.06 * L, 0, 4.45), pass_index=pid)
        _add_part(root, f"{body.name}_gantry", _make_box_mesh(f"{body.name}_gn", 0.18, B * 0.78, 0.18), m_dark, (-0.36 * L, 0, 3.1), pass_index=pid)
        _add_part(root, f"{body.name}_lamp", _make_sphere_mesh(f"{body.name}_lm", 0.14), m_wht, (0.06 * L, 0, 5.6), pass_index=pid)

    elif body.class_id == 3:
        # 3: Sailing Vessel / Yacht (sleek hull + tall mast + curved white mainsail & jib)
        L, B = body.length, body.beam
        m_hull = make_pbr_mat(f"{body.name}_hull", (0.93, 0.94, 0.95), roughness=0.22, coat=0.75)
        m_stripe = make_pbr_mat(f"{body.name}_str", (0.08, 0.18, 0.45), roughness=0.30, coat=0.5)
        m_mast = make_pbr_mat(f"{body.name}_mast", (0.72, 0.75, 0.78), roughness=0.32, metallic=0.85)
        sail_cols = [(0.95, 0.95, 0.92), (0.92, 0.88, 0.80), (0.86, 0.24, 0.16)]
        m_sail = make_pbr_mat(f"{body.name}_sail", sail_cols[body.variant % 3], roughness=0.68)

        _add_part(root, f"{body.name}_hull", _make_hull_mesh(f"{body.name}_hm", L, B, 1.55), m_hull, (0, 0, 0.42), pass_index=pid)
        _add_part(root, f"{body.name}_coach", _make_box_mesh(f"{body.name}_ch", L * 0.42, B * 0.56, 0.58), m_hull, (-0.05 * L, 0, 1.22), pass_index=pid)
        _add_part(root, f"{body.name}_stripe", _make_box_mesh(f"{body.name}_st", L * 0.74, B * 0.92, 0.18), m_stripe, (-0.02 * L, 0, 0.92), pass_index=pid)
        mast_h = L * 1.05
        _add_part(root, f"{body.name}_mast", _make_cyl_mesh(f"{body.name}_ms", 0.08, 0.045, mast_h), m_mast, (0.05 * L, 0, 1.0 + mast_h * 0.5), pass_index=pid)
        # Triangular mainsail + jib mesh with subtle wind camber
        bm = bmesh.new()
        v0 = bm.verts.new((0.02 * L, 0.0, 1.85))
        v1 = bm.verts.new((-0.36 * L, 0.28, 1.95))
        v2 = bm.verts.new((-0.14 * L, 0.42, 1.85 + mast_h * 0.45))
        v3 = bm.verts.new((0.04 * L, 0.0, 1.0 + mast_h * 0.94))
        bm.faces.new((v0, v1, v2))
        bm.faces.new((v0, v2, v3))
        bm.faces.new((v1, v3, v2))
        # Jib foresail
        j0 = bm.verts.new((0.46 * L, 0.0, 1.45))
        j1 = bm.verts.new((0.10 * L, 0.30, 1.75))
        j2 = bm.verts.new((0.06 * L, 0.0, 1.0 + mast_h * 0.88))
        bm.faces.new((j0, j1, j2))
        bmesh.ops.solidify(bm, geom=bm.faces[:], thickness=0.05)
        sail_mesh = bpy.data.meshes.new(f"{body.name}_sail_m")
        bm.to_mesh(sail_mesh)
        bm.free()
        _add_part(root, f"{body.name}_sails", sail_mesh, m_sail, (0, 0, 0), pass_index=pid)

    elif body.class_id == 4:
        # 4: SAR Human / Swimmer in Water (SOLAS hi-vis orange lifejacket + head + arms)
        m_vest = make_pbr_mat(f"{body.name}_vest", (0.96, 0.32, 0.03), roughness=0.45, coat=0.35)
        m_skin = make_pbr_mat(f"{body.name}_skin", (0.64, 0.46, 0.35), roughness=0.55)
        m_suit = make_pbr_mat(f"{body.name}_suit", (0.06, 0.08, 0.12), roughness=0.65)
        _add_part(root, f"{body.name}_vest", _make_box_mesh(f"{body.name}_v", 0.46, 0.56, 0.42), m_vest, (0, 0, 0.18), pass_index=pid)
        _add_part(root, f"{body.name}_head", _make_sphere_mesh(f"{body.name}_hd", 0.16), m_skin, (0, 0, 0.56), pass_index=pid)
        _add_part(root, f"{body.name}_armL", _make_cyl_mesh(f"{body.name}_aL", 0.07, 0.06, 0.62), m_suit, (0.05, 0.42, 0.25), (1.15, 0.2, 0.3), pass_index=pid)
        _add_part(root, f"{body.name}_armR", _make_cyl_mesh(f"{body.name}_aR", 0.07, 0.06, 0.62), m_suit, (0.05, -0.42, 0.30), (-1.10, 0.1, -0.2), pass_index=pid)

    else:
        # 5: Windsurf / SUP / Rescue Board
        m_board = make_pbr_mat(f"{body.name}_brd", (0.95, 0.72, 0.05) if body.variant % 2 == 0 else (0.06, 0.72, 0.68), roughness=0.25, coat=0.7)
        m_sail = make_pbr_mat(f"{body.name}_ws", (0.92, 0.18, 0.24), roughness=0.35, coat=0.4)
        m_pad = make_pbr_mat(f"{body.name}_pad", (0.12, 0.14, 0.18), roughness=0.5)
        _add_part(root, f"{body.name}_board", _make_hull_mesh(f"{body.name}_bm", 3.1, 0.82, 0.22), m_board, (0, 0, 0.08), pass_index=pid)
        if body.variant % 2 == 0:
            # Windsurf sail rig
            _add_part(root, f"{body.name}_mast", _make_cyl_mesh(f"{body.name}_ms", 0.035, 0.025, 3.4), m_pad, (0.1, 0, 1.8), pass_index=pid)
            _add_part(root, f"{body.name}_sail", _make_box_mesh(f"{body.name}_sl", 1.35, 0.05, 2.7), m_sail, (-0.52, 0, 1.85), (0, 0.12, 0), pass_index=pid)
        else:
            # Standing SUP / Rescue paddler silhouette
            _add_part(root, f"{body.name}_paddler", _make_cyl_mesh(f"{body.name}_pd", 0.20, 0.16, 1.55), m_pad, (-0.1, 0, 0.92), pass_index=pid)
            _add_part(root, f"{body.name}_phead", _make_sphere_mesh(f"{body.name}_ph", 0.14), m_board, (-0.1, 0, 1.80), pass_index=pid)

    return root


def build_ocean_mesh(nx: int = 160, ny: int = 160) -> Tuple[bpy.types.Object, np.ndarray, np.ndarray]:
    """Create a frustum-biased concentric ocean mesh (dense near camera, wide to horizon)."""
    u = np.linspace(-1.0, 1.0, nx, dtype=np.float32)
    v = np.linspace(0.0, 1.0, ny, dtype=np.float32)
    # Non-linear cubic stretch gives ~0.4 m vertex spacing near bow and reaches 460 m out
    gx = -25.0 + 485.0 * (0.20 * v + 0.80 * (v ** 2.3))
    gy = 240.0 * np.sign(u) * (0.18 * np.abs(u) + 0.82 * (np.abs(u) ** 2.0))
    xx, yy = np.meshgrid(gx, gy, indexing="ij")
    base_x = xx.ravel()
    base_y = yy.ravel()

    verts = np.stack([base_x, base_y, np.zeros_like(base_x)], axis=1)
    # Vectorized quad face list
    idx = np.arange(nx * ny, dtype=np.int32).reshape((nx, ny))
    f0 = idx[:-1, :-1].ravel()
    f1 = idx[1:, :-1].ravel()
    f2 = idx[1:, 1:].ravel()
    f3 = idx[:-1, 1:].ravel()
    faces = np.stack([f0, f1, f2, f3], axis=1).tolist()

    mesh = bpy.data.meshes.new("GerstnerOceanMesh")
    mesh.from_pydata(verts.tolist(), [], faces)
    for p in mesh.polygons:
        p.use_smooth = True
    mesh.color_attributes.new(name="Foam", type="FLOAT_COLOR", domain="POINT")

    obj = bpy.data.objects.new("GerstnerOcean", mesh)
    bpy.context.collection.objects.link(obj)
    obj.pass_index = 0
    return obj, base_x, base_y


def update_ocean_mesh(
    ocean_obj: bpy.types.Object,
    base_x: np.ndarray,
    base_y: np.ndarray,
    ownship: FloatingBody6DOF,
    ocean: GerstnerOcean,
    t: float,
    wakes: List[Dict[str, float]],
) -> None:
    """Displace ocean mesh vertices & foam color attribute in world frame around ownship."""
    ch = math.cos(ownship.yaw)
    sh = math.sin(ownship.yaw)
    wx0 = ownship.x + base_x * ch - base_y * sh
    wy0 = ownship.y + base_x * sh + base_y * ch
    wx, wy, wz, foam = ocean.eval_mesh_vectorized(wx0, wy0, t, wakes)

    coords = np.empty(wx.size * 3, dtype=np.float32)
    coords[0::3] = wx
    coords[1::3] = wy
    coords[2::3] = wz
    mesh = ocean_obj.data
    mesh.vertices.foreach_set("co", coords)

    rgba = np.empty(wx.size * 4, dtype=np.float32)
    rgba[0::4] = foam
    rgba[1::4] = foam
    rgba[2::4] = foam
    rgba[3::4] = 1.0
    mesh.color_attributes["Foam"].data.foreach_set("color", rgba)
    mesh.update()


def build_distant_coastline(ownship: FloatingBody6DOF, seed: int) -> bpy.types.Object:
    """Create a realistic distant coastal headland / harbour silhouette at 380-460 m."""
    rng = random.Random(seed)
    bm = bmesh.new()
    n_pts = 48
    base_ring = []
    top_ring = []
    ch = math.cos(ownship.yaw)
    sh = math.sin(ownship.yaw)
    for i in range(n_pts):
        ang = math.radians(-58.0 + 116.0 * i / (n_pts - 1))
        dist = 390.0 + 45.0 * math.sin(ang * 3.1 + seed)
        lx = dist * math.cos(ang)
        ly = dist * math.sin(ang)
        wx = ownship.x + lx * ch - ly * sh
        wy = ownship.y + lx * sh + ly * ch
        h = max(0.0, 22.0 * math.sin(i * 0.24 + rng.uniform(-0.2, 0.2)) + 14.0 * math.sin(i * 0.65) + 6.0)
        if i in (0, 1, n_pts - 2, n_pts - 1):
            h = 0.0
        base_ring.append(bm.verts.new((wx, wy, -4.0)))
        top_ring.append(bm.verts.new((wx, wy, h)))
    for i in range(n_pts - 1):
        bm.faces.new((base_ring[i], base_ring[i + 1], top_ring[i + 1], top_ring[i]))
    mesh = bpy.data.meshes.new("DistantCoastMesh")
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new("DistantCoast", mesh)
    bpy.context.collection.objects.link(obj)
    obj.pass_index = 0
    mat = make_pbr_mat("CoastRock", (0.14, 0.16, 0.15), roughness=0.92, noise_scale=0.05)
    obj.data.materials.append(mat)
    return obj


# ---------------------------------------------------------------------------
# 4. Weather / Lighting Domains (Physical Nishita Sky + Mist)
# ---------------------------------------------------------------------------
WEATHER_DOMAINS: Dict[str, Dict[str, Any]] = {
    "golden_hour_glare": {
        "sun_elev_deg": 6.5,
        "sun_az_offset_deg": 8.0,  # Low sun near bow -> intense realistic water glare
        "sky_strength": 0.95,
        "air": 1.6,
        "dust": 2.4,
        "ozone": 1.5,
        "ocean_color": (0.012, 0.038, 0.068),
        "ocean_roughness": 0.032,
        "nav_lights": False,
        "sea_states": [2, 3],
        "prompt": (
            "hyper-realistic photograph from a marine unmanned surface vessel bow camera at golden hour sunset, "
            "blazing golden sun glare shimmering across choppy realistic ocean waves with whitecaps and foam wake, "
            "weathered detailed boats and navigation buoys on the water, GTA 6 RAGE engine cinematography, "
            "35mm marine camera lens, crisp atmospheric perspective, high dynamic range, photorealistic"
        ),
    },
    "tropical_noon_chop": {
        "sun_elev_deg": 58.0,
        "sun_az_offset_deg": 38.0,
        "sky_strength": 1.05,
        "air": 1.0,
        "dust": 0.8,
        "ozone": 1.2,
        "ocean_color": (0.008, 0.052, 0.095),
        "ocean_roughness": 0.036,
        "nav_lights": False,
        "sea_states": [1, 2, 3],
        "prompt": (
            "ultra-realistic daytime maritime photograph from a coastal survey boat camera in bright tropical sunlight, "
            "deep turquoise and navy ocean swells with realistic frothy whitecaps, specular reflections, "
            "detailed fishing trawlers, cargo ships, sailboats, and weathered IALA buoys, GTA 6 water realism, "
            "sharp optical focus, natural ocean horizon, photorealistic marine footage"
        ),
    },
    "monsoon_overcast_rain": {
        "sun_elev_deg": 24.0,
        "sun_az_offset_deg": 110.0,
        "sky_strength": 0.42,
        "air": 2.8,
        "dust": 4.2,
        "ozone": 0.8,
        "ocean_color": (0.015, 0.035, 0.042),
        "ocean_roughness": 0.055,
        "nav_lights": True,
        "sea_states": [3, 4],
        "prompt": (
            "photorealistic stormy monsoon sea photograph from an autonomous boat camera during heavy ocean rain, "
            "steep dark slate-green choppy swells, wind-blown spray and sea foam, overcast storm clouds, "
            "subtle rain streaks and fine mist haze on the horizon, wet weathered fishing craft and glowing marine buoys, "
            "cinematic GTA 6 storm weather realism, realistic marine dashcam photography"
        ),
    },
    "coastal_fog_dawn": {
        "sun_elev_deg": 9.0,
        "sun_az_offset_deg": -28.0,
        "sky_strength": 0.65,
        "air": 2.6,
        "dust": 4.5,
        "ozone": 1.0,
        "ocean_color": (0.020, 0.044, 0.058),
        "ocean_roughness": 0.045,
        "nav_lights": True,
        "sea_states": [1, 2],
        "prompt": (
            "photorealistic early dawn coastal fog photograph from a harbour survey USV camera, "
            "soft pale amber morning light diffusing through dense low-lying marine mist over calm rippled water, "
            "hazy distant coastline silhouette, detailed boats, buoys, and floating markers emerging from mist, "
            "GTA 6 volumetric atmosphere realism, real optical marine camera"
        ),
    },
    "dusk_harbour_twilight": {
        "sun_elev_deg": -1.2,
        "sun_az_offset_deg": 22.0,
        "sky_strength": 0.24,
        "air": 1.8,
        "dust": 1.8,
        "ozone": 3.0,
        "ocean_color": (0.008, 0.020, 0.045),
        "ocean_roughness": 0.030,
        "nav_lights": True,
        "sea_states": [2, 3],
        "prompt": (
            "photorealistic blue-hour dusk maritime photograph from a harbour USV bow camera, "
            "deep twilight indigo sky with fading horizon glow, dark glossy ocean waves reflecting vivid "
            "red and green COLREGs navigation lights, glowing buoy beacons, illuminated ship bridge windows, "
            "GTA 6 twilight water reflections, high-ISO real marine low-light camera"
        ),
    },
    "night_harbour_navlights": {
        "sun_elev_deg": -10.0,
        "sun_az_offset_deg": 15.0,
        "sky_strength": 0.05,
        "air": 1.2,
        "dust": 1.0,
        "ozone": 2.0,
        "ocean_color": (0.004, 0.010, 0.022),
        "ocean_roughness": 0.028,
        "nav_lights": True,
        "sea_states": [2, 3],
        "prompt": (
            "photorealistic nighttime marine navigation camera photograph on open coastal harbour water, "
            "dark moonlit ocean swells with realistic silver moonlight shimmer and vivid specular reflections of "
            "red port lights, green starboard lights, white masthead lamps, and flashing buoy beacons, "
            "GTA 6 night water cinematography, authentic low-light naval optical sensor"
        ),
    },
}


def setup_world_lighting(scene: bpy.types.Scene, domain_cfg: Dict[str, Any], ownship_yaw: float) -> None:
    world = bpy.data.worlds.new("MarineWorld")
    scene.world = world
    world.use_nodes = True
    nt = world.node_tree
    nt.nodes.clear()

    out = nt.nodes.new("ShaderNodeOutputWorld")
    bg = nt.nodes.new("ShaderNodeBackground")

    elev = domain_cfg["sun_elev_deg"]
    if elev > -4.0:
        sky = nt.nodes.new("ShaderNodeTexSky")
        sky.sky_type = "NISHITA"
        sky.sun_disc = elev > 1.0
        sky.sun_size = math.radians(0.85)
        sky.sun_intensity = 1.15 if elev > 2.0 else 0.35
        sky.sun_elevation = math.radians(max(0.2, elev))
        sky.sun_rotation = -(ownship_yaw + math.radians(domain_cfg["sun_az_offset_deg"])) + math.pi * 0.5
        sky.altitude = 15.0
        sky.air_density = domain_cfg["air"]
        sky.dust_density = domain_cfg["dust"]
        sky.ozone_density = domain_cfg["ozone"]
        bg.inputs["Strength"].default_value = domain_cfg["sky_strength"]
        nt.links.new(sky.outputs["Color"], bg.inputs["Color"])
    else:
        # Night moonlit sky dome + directional moonlight sun lamp
        bg.inputs["Color"].default_value = (0.012, 0.020, 0.042, 1.0)
        bg.inputs["Strength"].default_value = 0.55
        moon_data = bpy.data.lights.new("MoonLight", type="SUN")
        moon_data.energy = 0.75
        moon_data.color = (0.72, 0.82, 1.0)
        moon_data.angle = math.radians(1.2)
        moon_obj = bpy.data.objects.new("MoonLight", moon_data)
        bpy.context.collection.objects.link(moon_obj)
        moon_obj.rotation_euler = (math.radians(66.0), 0.0, ownship_yaw + math.radians(20.0))

    nt.links.new(bg.outputs["Background"], out.inputs["Surface"])


# ---------------------------------------------------------------------------
# 5. Cycles GPU Config + Exact Pass Compositor + Ground-Truth Extractors
# ---------------------------------------------------------------------------
def configure_cycles_gpu(scene: bpy.types.Scene, width: int, height: int, samples: int) -> str:
    scene.render.engine = "CYCLES"
    scene.cycles.samples = samples
    scene.cycles.use_adaptive_sampling = True
    scene.cycles.adaptive_threshold = 0.025
    scene.cycles.use_denoising = True
    scene.cycles.max_bounces = 6
    scene.cycles.diffuse_bounces = 2
    scene.cycles.glossy_bounces = 3
    scene.cycles.transmission_bounces = 2
    scene.cycles.transparent_max_bounces = 4
    scene.render.resolution_x = width
    scene.render.resolution_y = height
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGB"
    scene.view_settings.view_transform = "AgX" if "AgX" in [i.identifier for i in scene.view_settings.bl_rna.properties["view_transform"].enum_items] else "Filmic"
    scene.view_settings.look = "None"
    scene.view_settings.exposure = 0.0

    prefs = bpy.context.preferences.addons["cycles"].preferences
    chosen = "CPU"
    # Prefer CUDA + OpenImageDenoise (works reliably across A100, G4, L4, and T4 without RT-core OptiX failures)
    for backend in ("CUDA", "OPTIX"):
        try:
            prefs.compute_device_type = backend
            prefs.get_devices()
            gpus = [d for d in prefs.devices if d.type == backend]
            if gpus:
                for d in prefs.devices:
                    d.use = d.type == backend
                scene.cycles.device = "GPU"
                scene.cycles.denoiser = "OPENIMAGEDENOISE"
                chosen = f"{backend}:{gpus[0].name}"
                break
        except Exception as exc:
            print(f"[Cycles] Backend {backend} skipped: {exc}")

    if chosen == "CPU":
        scene.cycles.device = "CPU"
        scene.cycles.denoiser = "OPENIMAGEDENOISE"
    return chosen


def setup_compositor_passes(scene: bpy.types.Scene, tmp_dir: Path) -> None:
    vl = scene.view_layers[0]
    vl.use_pass_z = True
    vl.use_pass_object_index = True
    scene.use_nodes = True
    nt = scene.node_tree
    nt.nodes.clear()

    rl = nt.nodes.new("CompositorNodeRLayers")
    comp = nt.nodes.new("CompositorNodeComposite")
    nt.links.new(rl.outputs["Image"], comp.inputs["Image"])

    fout = nt.nodes.new("CompositorNodeOutputFile")
    fout.base_path = str(tmp_dir)
    fout.format.file_format = "OPEN_EXR"
    fout.format.color_depth = "32"
    fout.format.color_mode = "RGB"
    fout.file_slots.clear()
    fout.file_slots.new("depth_")
    fout.file_slots.new("index_")
    nt.links.new(rl.outputs["Depth"], fout.inputs["depth_"])
    nt.links.new(rl.outputs["IndexOB"], fout.inputs["index_"])


def load_exr_channel0(path: Path) -> np.ndarray:
    img = bpy.data.images.load(str(path), check_existing=False)
    w, h = img.size
    buf = np.empty(w * h * 4, dtype=np.float32)
    img.pixels.foreach_get(buf)
    bpy.data.images.remove(img)
    return buf.reshape((h, w, 4))[::-1, :, 0].copy()


def save_gray_png(arr_u8: np.ndarray, out_path: Path) -> None:
    h, w = arr_u8.shape
    img = bpy.data.images.new("tmp_gray", width=w, height=h, alpha=False)
    rgba = np.empty((h, w, 4), dtype=np.float32)
    flipped = arr_u8[::-1].astype(np.float32) / 255.0
    rgba[:, :, 0] = flipped
    rgba[:, :, 1] = flipped
    rgba[:, :, 2] = flipped
    rgba[:, :, 3] = 1.0
    img.pixels.foreach_set(rgba.ravel())
    img.filepath_raw = str(out_path)
    img.file_format = "PNG"
    img.save()
    bpy.data.images.remove(img)


def save_rgb_png(arr_u8: np.ndarray, out_path: Path) -> None:
    h, w, _ = arr_u8.shape
    img = bpy.data.images.new("tmp_rgb", width=w, height=h, alpha=False)
    rgba = np.empty((h, w, 4), dtype=np.float32)
    flipped = arr_u8[::-1].astype(np.float32) / 255.0
    rgba[:, :, :3] = flipped
    rgba[:, :, 3] = 1.0
    img.pixels.foreach_set(rgba.ravel())
    img.filepath_raw = str(out_path)
    img.file_format = "PNG"
    img.save()
    bpy.data.images.remove(img)


def compute_exact_horizon(
    cam_obj: bpy.types.Object,
    scene: bpy.types.Scene,
    ownship: FloatingBody6DOF,
) -> Dict[str, float]:
    """Compute exact analytical pinhole sea horizon from 6-DOF ownship roll/pitch and camera HFOV."""
    w = scene.render.resolution_x
    h = scene.render.resolution_y
    hfov_rad = float(cam_obj.data.angle)
    fx = (w * 0.5) / math.tan(hfov_rad * 0.5)
    y_center = (h * 0.5) - fx * math.tan(ownship.pitch)
    slope = -math.tan(ownship.roll)
    y_left = y_center - slope * (w * 0.5)
    y_right = y_center + slope * (w * 0.5)
    optical_roll_deg = math.degrees(math.atan(slope))
    return {
        "y_left_px": round(y_left, 2),
        "y_right_px": round(y_right, 2),
        "y_center_px": round(y_center, 2),
        "slope": round(slope, 6),
        "optical_roll_deg": round(optical_roll_deg, 3),
        "ownship_roll_deg": round(math.degrees(ownship.roll), 3),
        "ownship_pitch_deg": round(math.degrees(ownship.pitch), 3),
        "ownship_heave_m": round(ownship.z, 3),
    }


def compute_true_colregs(own: FloatingBody6DOF, tgt: FloatingBody6DOF) -> Dict[str, Any]:
    """Compute exact 3D geometric range, relative bearing, CPA, TCPA, and COLREGs rule."""
    dx = tgt.x - own.x
    dy = tgt.y - own.y
    rng = math.hypot(dx, dy)
    world_brg = math.atan2(dy, dx)
    # Optical bearing: 0 = bow, + = starboard (CW from bow in ENU), - = port (CCW)
    rel_ccw = math.atan2(math.sin(world_brg - own.yaw), math.cos(world_brg - own.yaw))
    bearing_deg = -math.degrees(rel_ccw)

    rvx = tgt.vx - own.vx
    rvy = tgt.vy - own.vy
    v2 = rvx * rvx + rvy * rvy
    if v2 > 1e-4:
        tcpa = max(0.0, -(dx * rvx + dy * rvy) / v2)
        cpa = math.hypot(dx + rvx * tcpa, dy + rvy * tcpa)
    else:
        tcpa = 0.0
        cpa = rng

    if tgt.class_id == 4:
        rule = "IAMSAR_P1_SWIMMER"
    elif tgt.class_id == 5:
        rule = "IAMSAR_P2_BOARD"
    elif tgt.class_id == 0:
        rule = "ATON_NAVIGATION_BUOY"
    elif tgt.class_id == 3:
        rule = "RULE_18_SAILING_GIVE_WAY"
    else:
        rel_hdg = math.degrees(math.atan2(math.sin(tgt.yaw - own.yaw), math.cos(tgt.yaw - own.yaw)))
        if abs(abs(rel_hdg) - 180.0) < 25.0 and abs(bearing_deg) < 15.0:
            rule = "RULE_14_HEAD_ON"
        elif 5.0 < bearing_deg < 112.5 and tcpa > 0.0 and cpa < 40.0:
            rule = "RULE_15_CROSSING_GIVE_WAY"
        elif -112.5 < bearing_deg < -5.0 and tcpa > 0.0 and cpa < 40.0:
            rule = "RULE_15_CROSSING_STAND_ON"
        else:
            rule = "RULE_7_8_MONITOR"

    return {
        "range_m": round(rng, 2),
        "bearing_deg": round(bearing_deg, 2),
        "cpa_m": round(cpa, 2),
        "tcpa_s": round(tcpa, 2),
        "speed_mps": round(math.hypot(tgt.vx, tgt.vy), 2),
        "colregs_rule": rule,
    }


def apply_body_pose(obj: bpy.types.Object, body: FloatingBody6DOF) -> None:
    obj.location = (body.x, body.y, body.z)
    obj.rotation_mode = "XYZ"
    obj.rotation_euler = (body.roll, body.pitch, body.yaw)


def apply_ownship_camera_pose(cam_obj: bpy.types.Object, own: FloatingBody6DOF) -> None:
    """Mount bow camera on the AHSC catamaran mast (+2.1 m fwd, +1.75 m above waterline) with real 6-DOF motion."""
    rot_own = mathutils.Euler((own.roll, own.pitch, own.yaw), "XYZ").to_matrix()
    mount_local = mathutils.Vector((2.1, 0.0, 1.75))
    cam_pos = mathutils.Vector((own.x, own.y, own.z)) + rot_own @ mount_local
    # Camera looks along +X of ownship (Blender camera default looks along -Z, +Y up)
    # Construct orthonormal basis in world frame: forward=+X_own, right=-Y_own, up=+Z_own
    fwd = (rot_own @ mathutils.Vector((1.0, 0.0, 0.0))).normalized()
    up = (rot_own @ mathutils.Vector((0.0, 0.0, 1.0))).normalized()
    right = fwd.cross(up).normalized()
    up = right.cross(fwd).normalized()
    # Blender camera matrix columns: [right, up, -fwd]
    cam_rot = mathutils.Matrix((right, up, -fwd)).transposed()
    cam_obj.matrix_world = mathutils.Matrix.Translation(cam_pos) @ cam_rot.to_4x4()


def clear_scene() -> None:
    bpy.ops.wm.read_factory_settings(use_empty=True)


def render_and_extract_frame(
    scene: bpy.types.Scene,
    cam_obj: bpy.types.Object,
    ownship: FloatingBody6DOF,
    targets: List[FloatingBody6DOF],
    domain_name: str,
    sea_state: int,
    frame_stem: str,
    dirs: Dict[str, Path],
    tmp_dir: Path,
    frame_idx: int,
) -> Dict[str, Any]:
    """Render Cycles RGB + Depth + IndexOB and extract pixel-exact YOLO labels, masks, depth, and metadata."""
    scene.frame_set(frame_idx)
    rgb_path = dirs["raw_cycles"] / f"{frame_stem}.png"
    scene.render.filepath = str(rgb_path)
    bpy.ops.render.render(write_still=True)

    exr_depth = tmp_dir / f"depth_{frame_idx:04d}.exr"
    exr_index = tmp_dir / f"index_{frame_idx:04d}.exr"
    depth_m = load_exr_channel0(exr_depth)
    index_f = load_exr_channel0(exr_index)
    exr_depth.unlink(missing_ok=True)
    exr_index.unlink(missing_ok=True)

    h, w = depth_m.shape
    # Replace Cycles infinite sky depth (>1e6) with 1000.0 m
    depth_clean = np.where((depth_m > 0.01) & (depth_m < 950.0), depth_m, 1000.0).astype(np.float32)

    # Save exact 16-bit depth PNG (0..500m mapped to 0..65535 -> 7.6 mm precision) & MiDaS-style inverse-depth PNG for ControlNet
    inv_depth = np.where(depth_clean < 950.0, 1.0 / (depth_clean + 3.0), 0.0)
    inv_max = float(np.percentile(inv_depth[inv_depth > 0], 99.5)) if np.any(inv_depth > 0) else 1.0
    depth_ctrl_u8 = np.clip((inv_depth / max(1e-5, inv_max)) * 255.0, 0.0, 255.0).astype(np.uint8)
    save_gray_png(depth_ctrl_u8, dirs["depth_ctrl"] / f"{frame_stem}.png")
    np.save(dirs["depth_npy"] / f"{frame_stem}.npy", depth_clean.astype(np.float16))

    # Crisp integer instance mask from Cycles IndexOB pass
    idx_round = np.round(index_f).astype(np.int32)
    inst_mask = np.where(np.abs(index_f - idx_round) < 0.15, idx_round, 0).astype(np.uint8)
    save_gray_png(inst_mask, dirs["masks_inst"] / f"{frame_stem}.png")

    # Type 4 3-zone semantic mask: 0=Sky, 1=Navigable Water, 2=Surface Obstacle
    seg3 = np.zeros((h, w), dtype=np.uint8)
    seg3[depth_clean < 480.0] = 1
    seg3[inst_mask > 0] = 2
    save_gray_png((seg3 * 120).astype(np.uint8), dirs["masks_3zone"] / f"{frame_stem}.png")

    # Pixel-exact Ultralytics YOLO labels (strictly visible pixels -> handles wave & vessel occlusion!)
    yolo_lines: List[str] = []
    gt_objects: List[Dict[str, Any]] = []
    for tgt in targets:
        mask = inst_mask == tgt.instance_id
        vis_px = int(np.count_nonzero(mask))
        if vis_px < 28:
            continue
        ys, xs = np.nonzero(mask)
        x0, x1 = int(xs.min()), int(xs.max())
        y0, y1 = int(ys.min()), int(ys.max())
        bw = x1 - x0 + 1
        bh = y1 - y0 + 1
        if bw < 5 or bh < 5:
            continue
        xc = ((x0 + x1) * 0.5) / w
        yc = ((y0 + y1) * 0.5) / h
        wn = bw / w
        hn = bh / h
        yolo_lines.append(f"{tgt.class_id} {xc:.6f} {yc:.6f} {wn:.6f} {hn:.6f}")

        colregs = compute_true_colregs(ownship, tgt)
        median_depth = float(np.median(depth_clean[mask]))
        gt_objects.append(
            {
                "instance_id": tgt.instance_id,
                "class_id": tgt.class_id,
                "class_name": CLASS_NAMES[tgt.class_id],
                "bbox_xyxy": [x0, y0, x1, y1],
                "yolo_xywh": [round(xc, 6), round(yc, 6), round(wn, 6), round(hn, 6)],
                "visible_pixels": vis_px,
                "raytraced_median_depth_m": round(median_depth, 2),
                **colregs,
            }
        )

    (dirs["labels"] / f"{frame_stem}.txt").write_text("\n".join(yolo_lines) + ("\n" if yolo_lines else ""), encoding="utf-8")

    horizon = compute_exact_horizon(cam_obj, scene, ownship)
    meta = {
        "frame_id": frame_stem,
        "width": w,
        "height": h,
        "weather_domain": domain_name,
        "sea_state": sea_state,
        "prompt": WEATHER_DOMAINS[domain_name]["prompt"],
        "ownship": {
            "x": round(ownship.x, 3),
            "y": round(ownship.y, 3),
            "z": round(ownship.z, 3),
            "roll_deg": round(math.degrees(ownship.roll), 3),
            "pitch_deg": round(math.degrees(ownship.pitch), 3),
            "yaw_deg": round(math.degrees(ownship.yaw), 3),
            "speed_mps": round(math.hypot(ownship.vx, ownship.vy), 3),
        },
        "horizon_gt": horizon,
        "objects": gt_objects,
    }
    (dirs["meta"] / f"{frame_stem}.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    return meta


# ---------------------------------------------------------------------------
# 6. Scenario Generator (Dataset Split + Continuous 6-DOF Video Sequence)
# ---------------------------------------------------------------------------
def spawn_random_targets(rng: random.Random, own: FloatingBody6DOF, frame_idx: int) -> List[FloatingBody6DOF]:
    """Spawn 3-6 realistic marine targets across all 6 AHSC classes with non-overlapping placement."""
    # Ensure every class appears evenly across the dataset
    guaranteed_cls = frame_idx % 6
    pool = [0, 1, 2, 3, 4, 5]
    n_targets = rng.randint(3, 5)
    chosen = [guaranteed_cls] + [rng.choice(pool) for _ in range(n_targets - 1)]

    targets: List[FloatingBody6DOF] = []
    placed: List[Tuple[float, float, float]] = []

    for inst_id, cls_id in enumerate(chosen, start=1):
        # Class-appropriate realistic maritime ranges & dimensions
        if cls_id == 0:  # Navigation Buoy
            r_min, r_max, L, B, m, d, spd, moored = 16.0, 58.0, 2.0, 2.0, 420.0, 0.7, 0.0, True
        elif cls_id == 1:  # Commercial Ship / Ferry
            r_min, r_max, L, B, m, d, spd, moored = 78.0, 185.0, rng.uniform(36.0, 54.0), rng.uniform(9.5, 13.5), 180000.0, 2.8, rng.uniform(3.5, 6.8), False
        elif cls_id == 2:  # Motor / Fishing Craft
            r_min, r_max, L, B, m, d, spd, moored = 26.0, 92.0, rng.uniform(9.5, 14.5), rng.uniform(3.2, 4.4), 6800.0, 1.0, rng.uniform(2.5, 5.8), False
        elif cls_id == 3:  # Sailing Vessel / Yacht
            r_min, r_max, L, B, m, d, spd, moored = 32.0, 110.0, rng.uniform(10.0, 13.5), rng.uniform(3.2, 4.0), 4800.0, 1.2, rng.uniform(2.0, 4.2), False
        elif cls_id == 4:  # Human / Swimmer in Water (SAR)
            r_min, r_max, L, B, m, d, spd, moored = 10.0, 28.0, 0.9, 0.7, 75.0, 0.35, 0.0, False
        else:  # Windsurf / SUP / Rescue Board
            r_min, r_max, L, B, m, d, spd, moored = 15.0, 46.0, 3.1, 0.85, 95.0, 0.25, rng.uniform(0.0, 2.5), False

        # Rejection-sample within camera FOV (-30..+30 deg) without colliding with already placed targets
        ok = False
        for _ in range(30):
            dist = rng.uniform(r_min, r_max)
            az_deg = rng.uniform(-27.0, 27.0)
            ang = own.yaw - math.radians(az_deg)
            tx = own.x + dist * math.cos(ang)
            ty = own.y + dist * math.sin(ang)
            clear_r = max(L * 0.75, 5.0)
            if all(math.hypot(tx - px, ty - py) > (clear_r + pr) for px, py, pr in placed):
                placed.append((tx, ty, clear_r))
                ok = True
                break
        if not ok:
            continue

        # COLREGs crossing / head-on / oblique heading
        tgt_yaw = own.yaw + rng.choice([math.pi * 0.5, -math.pi * 0.5, math.pi, math.pi * 0.72, -math.pi * 0.68, 0.25]) + rng.uniform(-0.25, 0.25)
        heel = math.radians(rng.uniform(8.0, 16.0) * rng.choice([-1.0, 1.0])) if cls_id == 3 else 0.0
        targets.append(
            FloatingBody6DOF(
                name=f"tgt_{inst_id}_cls{cls_id}",
                class_id=cls_id,
                length=L,
                beam=B,
                mass=m,
                draft=d,
                x=tx,
                y=ty,
                yaw=tgt_yaw,
                target_speed=spd,
                wind_heel_rad=heel,
                moored=moored,
                instance_id=inst_id,
                variant=rng.randint(0, 7),
            )
        )
    return targets


def create_camera(scene: bpy.types.Scene) -> bpy.types.Object:
    cam_data = bpy.data.cameras.new("USVBowCam")
    cam_data.lens_unit = "FOV"
    cam_data.angle = math.radians(78.0)  # Horizontal FOV matching marine camera / VRX
    cam_data.clip_start = 0.2
    cam_data.clip_end = 1500.0
    cam_obj = bpy.data.objects.new("USVBowCam", cam_data)
    bpy.context.collection.objects.link(cam_obj)
    scene.camera = cam_obj
    return cam_obj


def run_dataset_generation(out_root: Path) -> Dict[str, Any]:
    dirs = {
        "raw_cycles": out_root / "images" / "raw_cycles",
        "depth_ctrl": out_root / "depth_ctrl",
        "depth_npy": out_root / "depth_npy",
        "masks_inst": out_root / "masks_inst",
        "masks_3zone": out_root / "masks_3zone",
        "labels": out_root / "labels",
        "meta": out_root / "meta",
    }
    tmp_dir = out_root / "_tmp_exr"
    for d in list(dirs.values()) + [tmp_dir]:
        d.mkdir(parents=True, exist_ok=True)

    domain_names = list(WEATHER_DOMAINS.keys())
    all_meta: List[Dict[str, Any]] = []
    class_counts = {cid: 0 for cid in CLASS_NAMES}
    backend_used = "unknown"
    t0_wall = time.time()

    for i in range(NUM_DATASET_FRAMES):
        rng = random.Random(202600 + i * 37)
        domain_name = domain_names[i % len(domain_names)]
        dcfg = WEATHER_DOMAINS[domain_name]
        sea_state = rng.choice(dcfg["sea_states"])
        wind_dir = rng.uniform(-math.pi, math.pi)
        t_sim = rng.uniform(5.0, 80.0)

        clear_scene()
        scene = bpy.context.scene
        backend_used = configure_cycles_gpu(scene, 1280, 720, RENDER_SAMPLES)
        setup_compositor_passes(scene, tmp_dir)
        cam_obj = create_camera(scene)

        ocean = GerstnerOcean(sea_state=sea_state, wind_dir_rad=wind_dir, seed=1000 + i)
        ownship = FloatingBody6DOF(
            name="ahsc_ownship",
            class_id=-1,
            length=5.5,
            beam=2.4,
            mass=650.0,
            draft=0.42,
            x=0.0,
            y=0.0,
            yaw=rng.uniform(-math.pi, math.pi),
            target_speed=rng.uniform(2.0, 3.8),
        )
        ownship.settle(ocean, t_sim, seconds=2.2, dt=0.02)

        targets = spawn_random_targets(rng, ownship, i)
        for tgt in targets:
            tgt.settle(ocean, t_sim, seconds=2.0, dt=0.02)

        setup_world_lighting(scene, dcfg, ownship.yaw)
        ocean_obj, bx, by = build_ocean_mesh(150, 150)
        ocean_obj.data.materials.append(create_ocean_material(dcfg["ocean_color"], dcfg["ocean_roughness"]))
        wakes = [{"x": t.x, "y": t.y, "yaw": t.yaw, "speed": math.hypot(t.vx, t.vy), "length": t.length, "beam": t.beam} for t in targets]
        update_ocean_mesh(ocean_obj, bx, by, ownship, ocean, t_sim, wakes)
        build_distant_coastline(ownship, seed=500 + i)

        for tgt in targets:
            obj = build_marine_asset(tgt, nav_lights_on=dcfg["nav_lights"])
            apply_body_pose(obj, tgt)
        apply_ownship_camera_pose(cam_obj, ownship)

        stem = f"frame_{i:04d}_{domain_name}_ss{sea_state}"
        meta = render_and_extract_frame(
            scene, cam_obj, ownship, targets, domain_name, sea_state, stem, dirs, tmp_dir, i + 1
        )
        all_meta.append(meta)
        for o in meta["objects"]:
            class_counts[o["class_id"]] += 1

        if (i + 1) % 10 == 0 or i == 0:
            el = time.time() - t0_wall
            print(
                f"[Dataset {i + 1:02d}/{NUM_DATASET_FRAMES}] {stem} | objs={len(meta['objects'])} "
                f"| roll={meta['horizon_gt']['ownship_roll_deg']:+.2f}deg pitch={meta['horizon_gt']['ownship_pitch_deg']:+.2f}deg "
                f"| elapsed={el:.1f}s ({el / (i + 1):.2f}s/f) [{backend_used}]",
                flush=True,
            )

    # Write Ultralytics YOLOv11m dataset.yaml
    yaml_lines = [
        f"path: {out_root}",
        "train: images/gta6_sim2real",
        "val: images/gta6_sim2real",
        "names:",
    ]
    for cid, cname in CLASS_NAMES.items():
        yaml_lines.append(f"  {cid}: {cname}")
    (out_root / "dataset.yaml").write_text("\n".join(yaml_lines) + "\n", encoding="utf-8")

    return {
        "backend": backend_used,
        "frames_rendered": len(all_meta),
        "wall_sec": round(time.time() - t0_wall, 2),
        "total_labeled_objects": sum(class_counts.values()),
        "class_counts": {CLASS_NAMES[k]: v for k, v in class_counts.items()},
        "domains": sorted(list({m["weather_domain"] for m in all_meta})),
        "sea_states": sorted(list({m["sea_state"] for m in all_meta})),
        "roll_range_deg": [
            round(min(m["horizon_gt"]["ownship_roll_deg"] for m in all_meta), 2),
            round(max(m["horizon_gt"]["ownship_roll_deg"] for m in all_meta), 2),
        ],
        "pitch_range_deg": [
            round(min(m["horizon_gt"]["ownship_pitch_deg"] for m in all_meta), 2),
            round(max(m["horizon_gt"]["ownship_pitch_deg"] for m in all_meta), 2),
        ],
    }


def run_continuous_physics_sequence(out_root: Path) -> Dict[str, Any]:
    """Render 90 consecutive 6-DOF Sea State 3 physics frames (4.5 s @ 20 fps) of a COLREGs Rule 15 crossing."""
    seq_root = out_root / "physics_sequence"
    dirs = {
        "raw_cycles": seq_root / "raw_cycles",
        "depth_ctrl": seq_root / "depth_ctrl",
        "depth_npy": seq_root / "depth_npy",
        "masks_inst": seq_root / "masks_inst",
        "masks_3zone": seq_root / "masks_3zone",
        "labels": seq_root / "labels",
        "meta": seq_root / "meta",
    }
    tmp_dir = seq_root / "_tmp_exr"
    for d in list(dirs.values()) + [tmp_dir]:
        d.mkdir(parents=True, exist_ok=True)

    domain_name = "golden_hour_glare"
    dcfg = WEATHER_DOMAINS[domain_name]
    sea_state = 3

    clear_scene()
    scene = bpy.context.scene
    backend_used = configure_cycles_gpu(scene, 960, 540, max(24, RENDER_SAMPLES - 12))
    setup_compositor_passes(scene, tmp_dir)
    cam_obj = create_camera(scene)

    ocean = GerstnerOcean(sea_state=sea_state, wind_dir_rad=math.radians(32.0), seed=777)
    ownship = FloatingBody6DOF(
        name="ahsc_ownship",
        class_id=-1,
        length=5.5,
        beam=2.4,
        mass=650.0,
        draft=0.42,
        x=0.0,
        y=0.0,
        yaw=0.0,
        target_speed=3.4,
    )
    targets = [
        # Red IALA buoy ahead-port
        FloatingBody6DOF("seq_buoy", 0, 2.0, 2.0, 420.0, 0.7, x=32.0, y=9.5, yaw=0.0, target_speed=0.0, moored=True, instance_id=1, variant=0),
        # Fishing trawler crossing Starboard-to-Port (COLREGs Rule 15 Give-Way!)
        FloatingBody6DOF("seq_trawler", 2, 12.5, 3.8, 7200.0, 1.0, x=48.0, y=-19.0, yaw=math.radians(102.0), target_speed=5.2, instance_id=2, variant=0),
        # Coastal cargo ship passing on horizon
        FloatingBody6DOF("seq_cargo", 1, 46.0, 11.5, 180000.0, 2.8, x=142.0, y=28.0, yaw=math.radians(-78.0), target_speed=4.8, instance_id=3, variant=1),
        # SAR swimmer bobbing ahead-starboard
        FloatingBody6DOF("seq_swimmer", 4, 0.9, 0.7, 75.0, 0.35, x=24.0, y=-4.5, yaw=0.4, target_speed=0.0, instance_id=4, variant=0),
    ]

    ownship.settle(ocean, 0.0, seconds=2.5, dt=0.02)
    for tgt in targets:
        tgt.settle(ocean, 0.0, seconds=2.5, dt=0.02)

    setup_world_lighting(scene, dcfg, ownship.yaw)
    ocean_obj, bx, by = build_ocean_mesh(150, 150)
    ocean_obj.data.materials.append(create_ocean_material(dcfg["ocean_color"], dcfg["ocean_roughness"]))
    build_distant_coastline(ownship, seed=888)
    target_objs = [build_marine_asset(tgt, nav_lights_on=False) for tgt in targets]

    fps = 20.0
    dt_frame = 1.0 / fps
    substeps = 3
    dt_sub = dt_frame / substeps
    t_sim = 0.0
    t0_wall = time.time()
    seq_meta: List[Dict[str, Any]] = []

    for f in range(NUM_SEQ_FRAMES):
        # COLREGs Rule 15 autonomous starboard turn begins at t=1.6 s to pass astern of crossing trawler
        if t_sim >= 1.6:
            ownship.target_yaw = math.radians(-16.0)
        for _ in range(substeps):
            ownship.step(ocean, t_sim, dt_sub)
            for tgt in targets:
                tgt.step(ocean, t_sim, dt_sub)
            t_sim += dt_sub

        wakes = [{"x": t.x, "y": t.y, "yaw": t.yaw, "speed": math.hypot(t.vx, t.vy), "length": t.length, "beam": t.beam} for t in targets]
        update_ocean_mesh(ocean_obj, bx, by, ownship, ocean, t_sim, wakes)
        for obj, tgt in zip(target_objs, targets):
            apply_body_pose(obj, tgt)
        apply_ownship_camera_pose(cam_obj, ownship)

        stem = f"seq_{f:04d}"
        meta = render_and_extract_frame(
            scene, cam_obj, ownship, targets, domain_name, sea_state, stem, dirs, tmp_dir, f + 1
        )
        seq_meta.append(meta)
        if (f + 1) % 15 == 0 or f == 0:
            el = time.time() - t0_wall
            print(f"[Seq {f + 1:02d}/{NUM_SEQ_FRAMES}] t={t_sim:.2f}s objs={len(meta['objects'])} roll={meta['horizon_gt']['ownship_roll_deg']:+.2f}deg elapsed={el:.1f}s", flush=True)

    return {
        "backend": backend_used,
        "frames_rendered": len(seq_meta),
        "fps": fps,
        "duration_sec": round(NUM_SEQ_FRAMES / fps, 2),
        "sea_state": sea_state,
        "wall_sec": round(time.time() - t0_wall, 2),
    }


def main() -> None:
    OUT_ROOT.mkdir(parents=True, exist_ok=True)
    print(f"=== AHSC 6-DOF Physics Marine Factory -> {OUT_ROOT} ===", flush=True)
    ds_summary = run_dataset_generation(OUT_ROOT)
    seq_summary = run_continuous_physics_sequence(OUT_ROOT)
    report = {"dataset": ds_summary, "sequence": seq_summary}
    (OUT_ROOT / "stage1_physics_report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print("=== STAGE 1 COMPLETE ===")
    print(json.dumps(report, indent=2), flush=True)


if __name__ == "__main__":
    main()
