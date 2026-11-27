"""Opt-in Fast DDS interface restriction for multi-homed hosts (static checks)."""

from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

DOCKER = Path(__file__).resolve().parents[1] / "docker"
NS = {"d": "http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"}
PROFILE_ENV = "FASTRTPS_DEFAULT_PROFILES_FILE"
TARGET = "/config/fastdds_interface.xml"


def _load(name):
    return yaml.safe_load((DOCKER / name).read_text())


def test_profile_restricts_udpv4_to_env_interface_and_disables_builtins():
    root = ET.parse(DOCKER / "fastdds_interface.xml").getroot()
    descriptors = root.findall("d:profiles/d:transport_descriptors/d:transport_descriptor", NS)
    assert len(descriptors) == 1
    descriptor = descriptors[0]
    assert descriptor.findtext("d:type", namespaces=NS) == "UDPv4"
    addresses = [a.text for a in descriptor.findall("d:interfaceWhiteList/d:address", NS)]
    assert addresses == ["${MFGP_DDS_INTERFACE}"]
    participant = root.find("d:profiles/d:participant", NS)
    assert participant.get("is_default_profile") == "true"
    rtps = participant.find("d:rtps", NS)
    assert rtps.findtext("d:useBuiltinTransports", namespaces=NS) == "false"
    assert rtps.findtext("d:userTransports/d:transport_id", namespaces=NS) == \
        descriptor.findtext("d:transport_id", namespaces=NS)


def _check_override(base_name, override_name, expected_services):
    base = _load(base_name)["services"]
    override = _load(override_name)["services"]
    assert set(override) == set(expected_services)
    for name, service in override.items():
        assert name in base, f"{override_name} names unknown service {name}"
        env = service["environment"]
        assert env[PROFILE_ENV] == TARGET
        assert env["MFGP_DDS_INTERFACE"].startswith("${MFGP_DDS_INTERFACE:?")
        assert service["volumes"] == [f"./fastdds_interface.xml:{TARGET}:ro"]


def test_laptop_override_covers_every_ros_service_of_the_laptop_role():
    _check_override("compose.yaml", "compose.dds.yaml",
                    {"central", "frame-registry", "readiness", "mission", "scenario-editor"})


def test_drone_override_covers_the_agent():
    _check_override("compose.drone.yaml", "compose.drone.dds.yaml", {"agent"})


def test_default_compose_files_do_not_load_a_profile():
    for name in ("compose.yaml", "compose.drone.yaml"):
        assert PROFILE_ENV not in (DOCKER / name).read_text()
        assert "fastdds_interface" not in (DOCKER / name).read_text()
