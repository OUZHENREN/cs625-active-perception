"""Pytest session hooks for CS625 offline & real-binary ROS 2 integration tests.

On WSL2 mirrored-network hosts (`lo` carrying secondary non-multicast addresses alongside
multiple NICs such as `eth0`/`eth3`), FastDDS default all-interface UDPv4 locator
selection can intermittently fail cross-process EDP discovery between compiled C++17
nodes and Python `rclpy` test harnesses.

When the caller has not already set `FASTRTPS_DEFAULT_PROFILES_FILE`, pin pytest
subprocesses to `SHM` + `UDPv4` on a single UP multicast IPv4 interface so every
cross-process C++17/ROS 2 test runs deterministically without hardcoding any IP or
modifying live robot runtime configuration.
"""

from __future__ import annotations

import ipaddress
import os
import re
import subprocess
import tempfile
from pathlib import Path

_TEMP_FASTDDS_XML: Path | None = None


def _pick_up_multicast_ipv4() -> str | None:
    """Return one UP, MULTICAST, non-loopback IPv4 address (prefers private LAN NICs)."""
    try:
        link_out = subprocess.check_output(
            ["ip", "-o", "link", "show"], text=True, stderr=subprocess.DEVNULL, timeout=2.0
        )
        addr_out = subprocess.check_output(
            ["ip", "-4", "-o", "addr", "show"], text=True, stderr=subprocess.DEVNULL, timeout=2.0
        )
    except Exception:
        return None

    mc_up_ifaces: set[str] = set()
    for line in link_out.splitlines():
        m = re.match(r"^\d+:\s+([^:@]+)[@:].*<([^>]+)>", line)
        if not m:
            continue
        iface, flags = m.group(1), set(m.group(2).split(","))
        if "UP" in flags and "MULTICAST" in flags and "LOOPBACK" not in flags:
            mc_up_ifaces.add(iface)

    candidates: list[tuple[int, str, str]] = []
    for line in addr_out.splitlines():
        parts = line.split()
        if len(parts) < 4:
            continue
        iface = parts[1]
        if iface not in mc_up_ifaces:
            continue
        ip = parts[3].split("/")[0]
        try:
            addr = ipaddress.IPv4Address(ip)
        except ValueError:
            continue
        if addr.is_loopback or addr.is_link_local or addr.is_multicast:
            continue
        prio = 0 if addr.is_private else 1
        candidates.append((prio, iface, ip))

    if not candidates:
        return None
    candidates.sort()
    return candidates[0][2]


def pytest_configure(config) -> None:  # noqa: ARG001
    global _TEMP_FASTDDS_XML
    # 2026-12-28 safety isolation: NEVER run offline pytest on default live-robot domain 0!
    cur_dom = os.environ.get("ROS_DOMAIN_ID", "").strip()
    if not cur_dom or cur_dom == "0":
        os.environ["ROS_DOMAIN_ID"] = os.environ.get("CS625_TEST_ROS_DOMAIN_ID", "101")
    if os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE"):
        return
    ip = _pick_up_multicast_ipv4()
    if not ip:
        return
    xml = f"""<?xml version="1.0" encoding="UTF-8"?>
<dds>
  <profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
    <transport_descriptors>
      <transport_descriptor>
        <transport_id>cs625_pytest_shm</transport_id>
        <type>SHM</type>
      </transport_descriptor>
      <transport_descriptor>
        <transport_id>cs625_pytest_udp4</transport_id>
        <type>UDPv4</type>
        <interfaceWhiteList>
          <address>{ip}</address>
        </interfaceWhiteList>
      </transport_descriptor>
    </transport_descriptors>
    <participant profile_name="cs625_pytest_local" is_default_profile="true">
      <rtps>
        <useBuiltinTransports>false</useBuiltinTransports>
        <userTransports>
          <transport_id>cs625_pytest_shm</transport_id>
          <transport_id>cs625_pytest_udp4</transport_id>
        </userTransports>
      </rtps>
    </participant>
  </profiles>
</dds>
"""
    with tempfile.NamedTemporaryFile(
        mode="w",
        encoding="utf-8",
        prefix="cs625_pytest_fastdds_",
        suffix=".xml",
        delete=False,
    ) as tf:
        tf.write(xml)
        _TEMP_FASTDDS_XML = Path(tf.name)
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(_TEMP_FASTDDS_XML)
    os.environ.setdefault("RMW_FASTRTPS_USE_QOS_FROM_XML", "0")


def pytest_unconfigure(config) -> None:  # noqa: ARG001
    global _TEMP_FASTDDS_XML
    if _TEMP_FASTDDS_XML is not None:
        try:
            _TEMP_FASTDDS_XML.unlink(missing_ok=True)
        except OSError:
            pass
        _TEMP_FASTDDS_XML = None
