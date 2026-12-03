"""Cross-repository engineering integrity and safety-logic verification suite."""

import json
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET
import yaml

REPO_ROOT = Path(__file__).resolve().parents[1]

sys.path.insert(0, str(REPO_ROOT / "ros2_ws" / "src" / "usv_ardupilot_bridge"))
sys.path.insert(0, str(REPO_ROOT / "ros2_ws" / "src" / "usv_vrx_integration"))
sys.path.insert(0, str(REPO_ROOT / "autopilot" / "scripts"))

from usv_ardupilot_bridge import BridgeConfig, FrontseatState, SafetyArbitrator
from usv_vrx_integration import DifferentialThrustMixer, MixerConfig
from mavlink_safety_check import audit_param_file


def test_safety_arbitrator_nominal_and_clamping():
    arb = SafetyArbitrator(BridgeConfig(max_surge_mps=5.14, max_yaw_rate_rps=0.65))
    fs = FrontseatState(connected=True, armed=True, mode="GUIDED")

    ok = arb.arbitrate(fs, desired_surge_mps=2.5, desired_yaw_rate_rps=0.2, cmd_age_sec=0.05, comms_age_sec=1.0, emergency_active=False, battery_pct=80.0)
    assert ok.permitted is True
    assert ok.linear_x == 2.5
    assert ok.angular_z == 0.2
    assert ok.requested_mode is None

    clamped = arb.arbitrate(fs, desired_surge_mps=12.0, desired_yaw_rate_rps=-3.0, cmd_age_sec=0.05, comms_age_sec=1.0, emergency_active=False)
    assert clamped.permitted is True
    assert clamped.linear_x == 5.14
    assert clamped.angular_z == -0.65


def test_safety_arbitrator_failsafes():
    arb = SafetyArbitrator()
    fs_guided = FrontseatState(connected=True, armed=True, mode="GUIDED")

    # Emergency stop immediately zeroes & requests HOLD
    em = arb.arbitrate(fs_guided, 3.0, 0.2, cmd_age_sec=0.05, comms_age_sec=1.0, emergency_active=True)
    assert em.permitted is False
    assert em.linear_x == 0.0 and em.angular_z == 0.0
    assert em.requested_mode == "HOLD"

    # Lost comms > 1 hour triggers mandatory RTL
    lost = arb.arbitrate(fs_guided, 2.5, 0.0, cmd_age_sec=0.05, comms_age_sec=3605.0, emergency_active=False)
    assert lost.permitted is False
    assert lost.requested_mode == "RTL"

    # Critical battery triggers mandatory RTL
    batt = arb.arbitrate(fs_guided, 2.5, 0.0, cmd_age_sec=0.05, comms_age_sec=1.0, emergency_active=False, battery_pct=12.0)
    assert batt.permitted is False
    assert batt.requested_mode == "RTL"

    # Manual RC override blocks backseat setpoints without fighting the operator
    fs_manual = FrontseatState(connected=True, armed=True, mode="MANUAL")
    man = arb.arbitrate(fs_manual, 2.5, 0.2, cmd_age_sec=0.05, comms_age_sec=1.0, emergency_active=False)
    assert man.permitted is False
    assert man.requested_mode is None

    # Stale backseat command (>0.5s) halts motion
    stale = arb.arbitrate(fs_guided, 2.5, 0.2, cmd_age_sec=0.8, comms_age_sec=1.0, emergency_active=False)
    assert stale.permitted is False
    assert stale.linear_x == 0.0


def test_vrx_differential_thrust_mixer():
    mixer = DifferentialThrustMixer(MixerConfig(max_slew_n_per_sec=10000.0))

    # Straight forward -> symmetric port/starboard thrust
    p, s = mixer.mix(surge_mps=2.0, yaw_rate_rps=0.0, dt_sec=0.1)
    assert p == s and p > 0.0

    # Positive yaw (CCW / turn to port) -> starboard thrusts more than port
    p_turn, s_turn = mixer.mix(surge_mps=2.0, yaw_rate_rps=0.4, dt_sec=0.1)
    assert s_turn > p_turn

    # Emergency stop zeroes both thrusters immediately (bypasses slew rate)
    p_stop, s_stop = mixer.mix(surge_mps=4.0, yaw_rate_rps=0.5, dt_sec=0.05, emergency_stop=True)
    assert p_stop == 0.0 and s_stop == 0.0


def test_ardupilot_param_safety_audit():
    param_path = REPO_ROOT / "autopilot" / "params" / "ahsc_aquilon_catamaran.param"
    failures = audit_param_file(param_path)
    assert failures == [], f"Safety audit failures: {failures}"


def test_all_yaml_configs_parse_cleanly():
    yaml_files = [
        p
        for ext in ("*.yaml", "*.yml")
        for p in REPO_ROOT.rglob(ext)
        if ".git" not in p.parts and ".codegraph" not in p.parts
    ]
    assert len(yaml_files) >= 4
    for yf in yaml_files:
        data = yaml.safe_load(yf.read_text(encoding="utf-8"))
        assert isinstance(data, dict), f"Expected YAML dict in {yf}"


def test_all_xml_urdf_world_and_json_parse_cleanly():
    xml_files = [
        p
        for ext in ("*.xml", "*.xacro", "*.world")
        for p in (REPO_ROOT / "ros2_ws" / "src").rglob(ext)
    ]
    assert len(xml_files) >= 13
    for xf in xml_files:
        ET.parse(xf)

    json_files = list((REPO_ROOT / "docs" / "videos").glob("*.json"))
    assert len(json_files) >= 2
    for jf in json_files:
        data = json.loads(jf.read_text(encoding="utf-8"))
        assert isinstance(data, dict), f"Expected JSON object in {jf}"


def test_no_gazebo_classic_regressions_in_ros2_ws():
    legacy_pattern = re.compile(r"\bgazebo_ros\b|libgazebo_ros_", re.IGNORECASE)
    for path in (REPO_ROOT / "ros2_ws" / "src").rglob("*"):
        if not path.is_file():
            continue
        if path.suffix in (".xml", ".xacro", ".world", ".py", ".txt"):
            text = path.read_text(encoding="utf-8", errors="ignore")
            m = legacy_pattern.search(text)
            assert m is None, f"Legacy Gazebo Classic reference '{m.group(0)}' in {path}"


def test_markdown_internal_links_resolve():
    md_files = [
        p
        for p in REPO_ROOT.rglob("*.md")
        if ".git" not in p.parts and ".codegraph" not in p.parts
    ]
    assert len(md_files) >= 8
    link_re = re.compile(r"\[[^\]]*\]\(([^)#]+)(?:#[^)]*)?\)")
    for md in md_files:
        text = md.read_text(encoding="utf-8", errors="ignore")
        for match in link_re.finditer(text):
            target = match.group(1).strip()
            if target.startswith(("http://", "https://", "mailto:", "file:")):
                continue
            resolved = (md.parent / target).resolve()
            assert resolved.exists(), f"Broken link '{target}' in {md.relative_to(REPO_ROOT)}"


def test_readme_image_assets_exist():
    readme = (REPO_ROOT / "README.md").read_text(encoding="utf-8")
    image_paths = re.findall(r"!\[[^\]]*\]\(([^)]+)\)", readme)
    assert len(image_paths) >= 7
    for rel in image_paths:
        if rel.startswith("http"):
            continue
        assert (REPO_ROOT / rel).exists(), f"Missing image referenced in README: {rel}"


def test_no_confidential_or_attribution_leaks():
    forbidden = [
        r"\bidex\b",
        r"\bindian navy\b",
        r"\bspark grant\b",
        r"\boc-?14\b",
        r"\bdisc-?14\b",
        r"\bpds\s+3\.",
        r"\bpru\s+4",
        r"generated with claude",
        r"co-authored-by:\s*claude",
    ]
    pattern = re.compile("|".join(forbidden), re.IGNORECASE)
    checked = 0
    for ext in ("*.md", "*.py", "*.yaml", "*.param", "*.sh"):
        for path in REPO_ROOT.rglob(ext):
            if path.name == "test_repo_integrity.py":
                continue
            text = path.read_text(encoding="utf-8", errors="ignore")
            m = pattern.search(text)
            assert m is None, f"Forbidden reference '{m.group(0)}' found in {path}"
            checked += 1
    assert checked >= 20
