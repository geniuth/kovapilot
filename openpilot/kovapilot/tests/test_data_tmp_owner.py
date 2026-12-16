"""KOVA kova_datatmp_1216: the AGNOS updater gets a writable /data/tmp (janpoo 2026-12-16 18:47).

The 1.0 updater is one nuitka file that unpacks itself under /data/tmp (tools/release/pack.sh); a /data/tmp left owned by
root made it fail at every start on janpoo's comma. agnos_init in launch_chffrplus.sh gives /data/tmp back to comma first.
KOVA: /data/tmp 가 root 소유면 AGNOS updater 가 못 떠서, launch_chffrplus.sh agnos_init 이 updater 고리 앞에서 comma 소유로 돌림.
"""
import os
import re
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
LAUNCH = ROOT / "launch_chffrplus.sh"


def agnos_init_body():
  match = re.search(r"^function agnos_init \{\n(.*?)^\}\n", LAUNCH.read_text(), re.M | re.S)
  assert match, "agnos_init not found"
  return match.group(1)


def kova_block(body):
  match = re.search(r"^ *# KOVA kova_datatmp_1216:.*?^( *if \[ -d /data/tmp \] .*?^ *fi\n)", body, re.M | re.S)
  assert match, "the KOVA kova_datatmp_1216 block is not in agnos_init"
  return match.group(1)


def run_block(tmp_path, mode):
  data_tmp = tmp_path / "data_tmp"
  data_tmp.mkdir()
  data_tmp.chmod(mode)
  calls = tmp_path / "sudo_calls"
  # the block as it is, on a test folder, with sudo writing down what it was asked
  script = f'sudo() {{ echo "$*" >> "{calls}"; }}\n' + kova_block(agnos_init_body()).replace("/data/tmp", str(data_tmp))
  try:
    result = subprocess.run(["bash", "-c", script], capture_output=True, text=True, timeout=10, check=False)
  finally:
    data_tmp.chmod(0o755)
  return result, (calls.read_text() if calls.exists() else ""), data_tmp


def test_block_is_before_the_updater_loop():
  body = agnos_init_body()
  block = kova_block(body)
  assert body.index('if [ "$(< /VERSION)" != "$AGNOS_VERSION" ]; then') < body.index(block) < body.index("    while true; do")
  assert body.count("/common/hardware/comma/updater") == 1


@pytest.mark.skipif(os.geteuid() == 0, reason="root can write to any folder")
def test_a_folder_comma_cannot_write_is_given_to_comma(tmp_path):
  result, calls, data_tmp = run_block(tmp_path, 0o555)
  assert result.returncode == 0, result.stderr
  assert calls == f"chown comma:comma {data_tmp}\n"


def test_a_writable_folder_is_left_alone(tmp_path):
  result, calls, _ = run_block(tmp_path, 0o755)
  assert result.returncode == 0, result.stderr
  assert calls == ""
