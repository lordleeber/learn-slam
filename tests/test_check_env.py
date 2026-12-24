"""Spec for scripts/check_env.sh (ROADMAP step-1): it really queries OS,
kernel, GPU/VRAM, driver, CUDA, RAM, ROS 2, Gazebo, compilers, CMake and
Python, and prints Markdown that can be pasted into docs/baseline.md.
A missing tool is reported, not fatal, and nothing is invented.
"""
import os
import stat

from conftest import SCRIPTS, run

SCRIPT = SCRIPTS / "check_env.sh"
ROWS = ["OS", "Kernel", "CPU", "RAM", "GPU", "VRAM", "NVIDIA driver", "CUDA",
        "ROS 2", "Gazebo", "gcc", "g++", "CMake", "Python"]


def fake_bin(dir_, name, body):
    p = dir_ / name
    p.write_text("#!/bin/sh\n" + body)
    p.chmod(p.stat().st_mode | stat.S_IEXEC)


def table_rows(out):
    rows = {}
    for line in out.splitlines():
        if line.startswith("| ") and not line.startswith("| 項目") and "---" not in line:
            cells = [c.strip() for c in line.strip("|").split("|")]
            rows[cells[0]] = cells
    return rows


def test_prints_every_row_and_exits_0():
    r = run(["bash", SCRIPT], timeout=120)
    assert r.returncode == 0, r.stderr
    rows = table_rows(r.stdout)
    for name in ROWS:
        assert name in rows, (name, r.stdout)
    assert "check_env.sh" in r.stdout  # says which tool produced it
    assert r.stdout.lstrip().startswith("### ")  # pasteable section


def test_missing_gpu_tools_are_reported_not_invented(tmp_path):
    # Only basic system dirs on PATH: no nvidia-smi, nvcc, ros2 or gz.
    bindir = tmp_path / "bin"
    bindir.mkdir()
    for tool in ["nvidia-smi", "nvcc", "ros2", "gz"]:
        assert not (bindir / tool).exists()
    env = {"PATH": f"{bindir}:/usr/bin:/bin", "ROS_DISTRO": "",
           "CHECK_ENV_ROS_ROOT": str(tmp_path / "no-ros"),
           "CHECK_ENV_CUDA_ROOT": str(tmp_path / "no-cuda")}
    if any(os.path.exists(f"/usr/bin/{t}") for t in ["nvidia-smi", "nvcc", "gz", "ros2"]):
        return  # this machine really has them in /usr/bin; nothing to test here
    r = run(["bash", SCRIPT], env=env, timeout=120)
    assert r.returncode == 0, r.stderr
    rows = table_rows(r.stdout)
    for name in ["GPU", "VRAM", "NVIDIA driver", "CUDA", "ROS 2", "Gazebo"]:
        assert "未偵測到" in rows[name][2], rows[name]


def test_reads_gpu_from_nvidia_smi_query_output(tmp_path):
    bindir = tmp_path / "bin"
    bindir.mkdir()
    # nvidia-smi --query-gpu=name,memory.total,driver_version
    #   --format=csv,noheader  prints one CSV line per GPU.
    fake_bin(bindir, "nvidia-smi",
             'case "$*" in *--query-gpu*) echo "Fake GPU 9000, 24576 MiB, 999.12";;'
             ' *) echo "| NVIDIA-SMI 999.12   Driver Version: 999.12   CUDA Version: 13.9 |";; esac\n')
    fake_bin(bindir, "nvcc", 'echo "Cuda compilation tools, release 13.9, V13.9.77"\n')
    r = run(["bash", SCRIPT], env={"PATH": f"{bindir}:/usr/bin:/bin"}, timeout=120)
    assert r.returncode == 0, r.stderr
    rows = table_rows(r.stdout)
    assert "Fake GPU 9000" in rows["GPU"][2]
    assert "24576 MiB" in rows["VRAM"][2]
    assert "999.12" in rows["NVIDIA driver"][2]
    assert "13.9" in rows["CUDA"][2]


def test_hanging_probe_does_not_hang_the_script(tmp_path):
    bindir = tmp_path / "bin"
    bindir.mkdir()
    fake_bin(bindir, "nvidia-smi", "sleep 600\n")
    r = run(["bash", SCRIPT], env={"PATH": f"{bindir}:/usr/bin:/bin",
                                    "CHECK_ENV_TIMEOUT": "2"}, timeout=90)
    assert r.returncode == 0, r.stderr
    assert "逾時" in table_rows(r.stdout)["GPU"][2]
