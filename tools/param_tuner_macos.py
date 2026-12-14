"""DART Parameter Tuner & Guided Build/Flash Server.

Zero third-party dependencies (Python standard library only).
Launches a local HTTP server bound to 127.0.0.1 and opens the Apple/OpenAI-style
web workbench in an app-mode desktop window (Edge/Chrome --app fallback to browser).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import mimetypes
import os
import re
import shutil
import socket
import subprocess
import sys
import threading
import time
import urllib.parse
import uuid
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

TOOLS_DIR = Path(__file__).resolve().parent
ROOT = TOOLS_DIR.parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from param_schema import (  # noqa: E402
    CATEGORIES,
    PARAMETERS,
    compute_header_updates,
    read_current_values,
    write_header_updates,
)

BUILD_DIR = ROOT / "build" / "native"
BACKUP_ROOT = ROOT.parent / "固件备份"
PRESET_DIR = ROOT / "build" / "param_presets"
UI_HTML = TOOLS_DIR / "param_tuner_ui_macos.html"
ASSETS_DIR = TOOLS_DIR / "assets"

# Fixed workstation defaults from docs/烧录教程.md, overridable via environment variables
DEFAULT_ARM_GCC_BIN = r"C:\Users\Hu\Documents\Codex\2026-11-02\zhe\work\toolchain\bin"
DEFAULT_MSYS_BINS = [r"D:\CppDev\msys64\ucrt64\bin", r"D:\CppDev\msys64\usr\bin"]
DEFAULT_OPENOCD = r"C:\Users\Hu\Documents\Codex\2026-11-02\zhe\work\hardware_tools\xpack-openocd-0.12.0-7\bin\openocd.exe"
DEFAULT_OPENOCD_SCRIPTS = r"C:\Users\Hu\Documents\Codex\2026-11-02\zhe\work\hardware_tools\xpack-openocd-0.12.0-7\openocd\scripts"
DEFAULT_DFU_UTIL = r"C:\Users\Hu\Documents\Codex\2026-11-02\zhe\work\hardware_tools\dfu-util\dfu-util-0.11-binaries\win64\dfu-util.exe"


def _newest_glob(base: Path, pattern: str) -> Optional[Path]:
    try:
        if not base.exists():
            return None
        matches = sorted(base.glob(pattern), key=lambda p: str(p), reverse=True)
        return matches[0] if matches else None
    except OSError:
        return None


def _macos_cubeide_plugins() -> Path:
    return Path("/Applications/STM32CubeIDE.app/Contents/Eclipse/plugins")


def _extra_build_bins() -> List[str]:
    bins: List[str] = []
    if os.name == "nt":
        bins.extend(p for p in DEFAULT_MSYS_BINS if Path(p).exists())
    elif sys.platform == "darwin":
        plugins = _macos_cubeide_plugins()
        for pat in (
            "com.st.stm32cube.ide.mcu.externaltools.cmake.*/tools/bin",
            "com.st.stm32cube.ide.mcu.externaltools.ninja.*/tools/bin",
            "com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.*/tools/bin",
        ):
            found = _newest_glob(plugins, pat)
            if found and found.is_dir():
                bins.append(str(found))
        for common in ("/opt/homebrew/bin", "/usr/local/bin"):
            if Path(common).is_dir():
                bins.append(common)
    return bins


def _resolve_arm_gcc_bin() -> str:
    env_val = os.environ.get("ARM_GCC_BIN")
    if env_val and Path(env_val).exists():
        return env_val
    if os.name == "nt" and Path(DEFAULT_ARM_GCC_BIN).exists():
        return DEFAULT_ARM_GCC_BIN
    found = shutil.which("arm-none-eabi-gcc")
    if found:
        return str(Path(found).parent)
    if sys.platform == "darwin":
        for base, pat in (
            (_macos_cubeide_plugins(), "com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.*/tools/bin"),
            (Path.home() / "Library/xPacks/@xpack-dev-tools/arm-none-eabi-gcc", "*/.content/bin"),
        ):
            cand = _newest_glob(base, pat)
            if cand and (cand / "arm-none-eabi-gcc").exists():
                return str(cand)
    return DEFAULT_ARM_GCC_BIN if os.name == "nt" else ""


def _resolve_openocd() -> Tuple[str, str]:
    openocd = ""
    env_ocd = os.environ.get("DART_OPENOCD")
    if env_ocd and Path(env_ocd).exists():
        openocd = env_ocd
    elif os.name == "nt" and Path(DEFAULT_OPENOCD).exists():
        openocd = DEFAULT_OPENOCD
    elif sys.platform == "darwin":
        # Prefer native arm64 xPack / Homebrew OpenOCD before STM32CubeIDE's x86_64 bundle.
        xpack = _newest_glob(Path.home() / "Library/xPacks/@xpack-dev-tools/openocd", "*/.content/bin/openocd")
        for cand in (xpack, Path("/opt/homebrew/bin/openocd"), Path("/usr/local/bin/openocd")):
            if cand and cand.exists():
                openocd = str(cand)
                break
    if not openocd:
        found = shutil.which("openocd")
        if found:
            openocd = found
        elif os.name == "nt":
            openocd = DEFAULT_OPENOCD

    scripts = ""
    env_scripts = os.environ.get("DART_OPENOCD_SCRIPTS")
    if env_scripts and Path(env_scripts).exists():
        scripts = env_scripts
    elif os.name == "nt" and Path(DEFAULT_OPENOCD_SCRIPTS).exists():
        scripts = DEFAULT_OPENOCD_SCRIPTS
    elif openocd and Path(openocd).exists():
        root = Path(openocd).resolve().parent.parent
        for rel in ("openocd/scripts", "share/openocd/scripts", "scripts"):
            cand = root / rel
            if cand.is_dir():
                scripts = str(cand)
                break
        if not scripts and sys.platform == "darwin":
            st = _newest_glob(_macos_cubeide_plugins(), "com.st.stm32cube.ide.mcu.debug.openocd_*/resources/openocd/st_scripts")
            if st and st.is_dir():
                scripts = str(st)
    if not scripts and os.name == "nt":
        scripts = DEFAULT_OPENOCD_SCRIPTS
    return openocd, scripts


def _resolve_stm32_programmer_cli() -> str:
    env_cli = os.environ.get("DART_STM32_PROGRAMMER_CLI")
    if env_cli and Path(env_cli).exists():
        return env_cli
    found = shutil.which("STM32_Programmer_CLI")
    if found:
        return found
    if sys.platform == "darwin":
        cand = _newest_glob(
            _macos_cubeide_plugins(),
            "com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.*/tools/bin/STM32_Programmer_CLI",
        )
        if cand and cand.exists():
            return str(cand)
        standalone = Path(
            "/Applications/STMicroelectronics/STM32Cube/STM32CubeProgrammer/"
            "STM32CubeProgrammer.app/Contents/MacOs/bin/STM32_Programmer_CLI"
        )
        if standalone.exists():
            return str(standalone)
    return ""


def _resolve_tool(env_key: str, default_path: str, fallback_name: Optional[str] = None) -> str:
    env_val = os.environ.get(env_key)
    if env_val and Path(env_val).exists():
        return env_val
    if os.name == "nt" and default_path and Path(default_path).exists():
        return default_path
    if fallback_name:
        search_path = os.pathsep.join(_extra_build_bins() + [os.environ.get("PATH", "")])
        found = shutil.which(fallback_name, path=search_path)
        if found:
            return found
    return default_path if os.name == "nt" else ""


def _tool_paths() -> Dict[str, str]:
    arm_bin = _resolve_arm_gcc_bin()
    openocd, scripts = _resolve_openocd()
    dfu_util = _resolve_tool("DART_DFU_UTIL", DEFAULT_DFU_UTIL, "dfu-util")
    stm32_cli = _resolve_stm32_programmer_cli()
    return {
        "arm_gcc_bin": arm_bin,
        "openocd": openocd,
        "openocd_scripts": scripts,
        "dfu_util": dfu_util,
        "stm32_programmer_cli": stm32_cli,
    }


def _build_env() -> Dict[str, str]:
    env = os.environ.copy()
    paths = _tool_paths()
    extra_bins = _extra_build_bins()
    if paths["arm_gcc_bin"] and Path(paths["arm_gcc_bin"]).exists() and paths["arm_gcc_bin"] not in extra_bins:
        extra_bins.append(paths["arm_gcc_bin"])
    if extra_bins:
        env["PATH"] = os.pathsep.join(extra_bins) + os.pathsep + env.get("PATH", "")
    if paths["arm_gcc_bin"]:
        env["ARM_GCC_BIN"] = paths["arm_gcc_bin"].replace("\\", "/")
    return env


def read_manifests() -> Dict[str, Any]:
    out: Dict[str, Any] = {}
    limits = {"f103": 65536, "h750": 131072}
    for chip in ("f103", "h750"):
        mpath = BUILD_DIR / chip / "manifest.json"
        bpath = BUILD_DIR / chip / f"dart_{chip}.bin"
        if mpath.exists() and bpath.exists():
            try:
                m = json.loads(mpath.read_text(encoding="utf-8"))
                data = bpath.read_bytes()
                actual_sha = hashlib.sha256(data).hexdigest()
                mtime = mpath.stat().st_mtime
                out[chip] = {
                    "ready": actual_sha == m.get("sha256"),
                    "version": m.get("version", ""),
                    "target": m.get("target", ""),
                    "flash_bytes": len(data),
                    "flash_limit": limits[chip],
                    "sha256": m.get("sha256", ""),
                    "updated_at": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(mtime)),
                }
                continue
            except Exception:
                pass
        out[chip] = {
            "ready": False,
            "version": "",
            "target": "",
            "flash_bytes": 0,
            "flash_limit": limits[chip],
            "sha256": "",
            "updated_at": "",
        }
    return out


def list_backups(limit: int = 12) -> List[Dict[str, Any]]:
    try:
        if not BACKUP_ROOT.exists():
            return []
        entries = sorted(BACKUP_ROOT.iterdir(), key=lambda p: p.name, reverse=True)
    except OSError:
        return []
    items: List[Dict[str, Any]] = []
    for entry in entries:
        if not entry.is_dir():
            continue
        chip = "f103" if entry.name.startswith("f103_") else ("h750" if entry.name.startswith("h750_") else None)
        if not chip:
            continue
        orig = entry / "original.bin"
        if not orig.exists():
            continue
        expected_size = 65536 if chip == "f103" else 131072
        if orig.stat().st_size != expected_size:
            continue
        sha = ""
        report_file = entry / "report.json"
        if report_file.exists():
            try:
                rep = json.loads(report_file.read_text(encoding="utf-8"))
                sha = rep.get("original_sha256", "")
            except Exception:
                pass
        items.append({
            "chip": chip,
            "name": entry.name,
            "path": str(orig),
            "sha256": sha[:12] if sha else "",
            "size": expected_size,
        })
        if len(items) >= limit:
            break
    return items


# ────────────────────────── USB Polling (Windows PnP / macOS IORegistry) ──────────────────────────

_usb_cache_lock = threading.Lock()
_usb_cache: Dict[str, Any] = {"ts": 0.0, "data": None}


def _parse_macos_ioreg_usb(raw: str) -> Dict[str, Any]:
    result: Dict[str, Any] = {
        "f103_dap": False,
        "f103_com": "",
        "f103_label": "",
        "h750_dfu": False,
        "h750_msc": False,
        "h750_label": "",
        "error": "",
    }
    for block in re.split(r"(?=\+-o\s)", raw):
        if not block.strip():
            continue
        vid_m = re.search(r'"idVendor"\s*=\s*(0x[0-9a-fA-F]+|\d+)', block)
        pid_m = re.search(r'"idProduct"\s*=\s*(0x[0-9a-fA-F]+|\d+)', block)
        if not vid_m or not pid_m:
            continue
        vid = int(vid_m.group(1), 0)
        pid = int(pid_m.group(1), 0)
        name_m = re.search(r'"(?:USB Product Name|kUSBProductString)"\s*=\s*"([^"]*)"', block)
        name = name_m.group(1).strip() if name_m else ""
        if vid == 0x2E3C:
            result["f103_dap"] = True
            if name or not result["f103_label"]:
                result["f103_label"] = name or f"DartDAP (2E3C:{pid:04X})"
        elif vid == 0x0483:
            if pid == 0xDF11 or "DFU" in name.upper():
                result["h750_dfu"] = True
                result["h750_label"] = name or "STM32 DFU in FS Mode (0483:DF11)"
            elif pid == 0x5720 or "MASS STORAGE" in name.upper():
                result["h750_msc"] = True
                if not result["h750_dfu"]:
                    result["h750_label"] = name or "H750 USB 读卡模式 (0483:5720)"
    return result


def _detect_usb_macos() -> Dict[str, Any]:
    result: Dict[str, Any] = {
        "f103_dap": False,
        "f103_com": "",
        "f103_label": "",
        "h750_dfu": False,
        "h750_msc": False,
        "h750_label": "",
        "error": "",
    }
    try:
        proc = subprocess.run(
            ["ioreg", "-p", "IOUSB", "-l", "-w", "0"],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            errors="replace",
            timeout=5,
        )
        if proc.returncode == 0 and proc.stdout:
            result = _parse_macos_ioreg_usb(proc.stdout)
    except Exception as exc:
        result["error"] = str(exc)

    try:
        from serial.tools import list_ports  # type: ignore

        for port in list_ports.comports():
            if port.vid == 0x2E3C:
                result["f103_dap"] = True
                result["f103_com"] = port.device
                if port.description and not result["f103_label"]:
                    result["f103_label"] = port.description
                break
    except Exception:
        pass
    return result


def detect_usb_devices(force: bool = False) -> Dict[str, Any]:
    now = time.time()
    with _usb_cache_lock:
        if not force and _usb_cache["data"] is not None and (now - _usb_cache["ts"]) < 0.9:
            return _usb_cache["data"]

    result: Dict[str, Any] = {
        "f103_dap": False,
        "f103_com": "",
        "f103_label": "",
        "h750_dfu": False,
        "h750_msc": False,
        "h750_label": "",
        "error": "",
    }
    if sys.platform == "darwin":
        result = _detect_usb_macos()
        with _usb_cache_lock:
            _usb_cache["ts"] = time.time()
            _usb_cache["data"] = result
        return result
    if os.name != "nt":
        result["error"] = "当前平台暂不支持自动 USB 检测"
        return result

    ps_script = (
        "$devs = Get-PnpDevice -PresentOnly -ErrorAction SilentlyContinue | "
        "Where-Object { $_.InstanceId -match 'VID_2E3C|VID_0483' } | "
        "Select-Object InstanceId, FriendlyName, Class; "
        "if ($null -eq $devs) { '[]' } else { @($devs) | ConvertTo-Json -Compress }"
    )
    try:
        proc = subprocess.run(
            ["powershell", "-NoProfile", "-Command", ps_script],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            errors="replace",
            timeout=5,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        )
        raw = proc.stdout.strip()
        devs = json.loads(raw) if raw else []
        if isinstance(devs, dict):
            devs = [devs]
        for d in devs:
            iid = (d.get("InstanceId") or "").upper()
            name = d.get("FriendlyName") or ""
            if "VID_2E3C" in iid:
                result["f103_dap"] = True
                if not result["f103_label"]:
                    result["f103_label"] = name
                m = re.search(r"\b(COM\d+)\b", name, re.IGNORECASE)
                if m:
                    result["f103_com"] = m.group(1).upper()
                    result["f103_label"] = name
            if "VID_0483" in iid:
                if "PID_DF11" in iid or "DFU" in name.upper():
                    result["h750_dfu"] = True
                    result["h750_label"] = name or "STM32 DFU in FS Mode (0483:DF11)"
                elif "PID_5720" in iid or "MASS STORAGE" in name.upper() or "大容量" in name:
                    result["h750_msc"] = True
                    if not result["h750_dfu"]:
                        result["h750_label"] = name or "H750 USB 读卡模式 (0483:5720)"
    except Exception as exc:
        result["error"] = str(exc)

    with _usb_cache_lock:
        _usb_cache["ts"] = time.time()
        _usb_cache["data"] = result
    return result


def query_f103_status(com_port: str) -> str:
    """Query STATUS from F103 PC USART3 (115200 baud)."""
    if not com_port:
        return ""
    if os.name != "nt":
        if not re.fullmatch(r"/dev/(?:cu|tty)[A-Za-z0-9._-]+", com_port):
            return ""
        try:
            import serial  # type: ignore

            with serial.Serial(com_port, 115200, timeout=0.4, write_timeout=0.4) as ser:
                time.sleep(0.12)
                ser.reset_input_buffer()
                ser.write(b"STATUS\r\n")
                ser.flush()
                time.sleep(0.25)
                chunks: List[bytes] = []
                deadline = time.monotonic() + 0.5
                while time.monotonic() < deadline:
                    n = ser.in_waiting
                    data = ser.read(n if n > 0 else 1)
                    if not data:
                        if chunks:
                            break
                        continue
                    chunks.append(data)
                return b"".join(chunks).decode("ascii", "replace").strip()
        except Exception:
            return ""
    if not re.fullmatch(r"COM\d+", com_port, re.IGNORECASE):
        return ""
    ps_script = (
        f"$p = New-Object System.IO.Ports.SerialPort '{com_port}',115200,'None',8,'one'; "
        "$p.ReadTimeout = 400; $p.WriteTimeout = 400; "
        "try { $p.Open(); Start-Sleep -Milliseconds 120; $p.DiscardInBuffer(); "
        "$p.Write(\"STATUS`r`n\"); Start-Sleep -Milliseconds 250; "
        "$p.ReadExisting() } catch { '' } finally { if ($p.IsOpen) { $p.Close() } }"
    )
    try:
        proc = subprocess.run(
            ["powershell", "-NoProfile", "-Command", ps_script],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            errors="replace",
            timeout=4,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        )
        return proc.stdout.strip()
    except Exception:
        return ""


# ────────────────────────── Background Job Manager ──────────────────────────

class JobManager:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._jobs: Dict[str, Dict[str, Any]] = {}
        self._active_kind: Optional[str] = None

    def create(self, kind: str, title: str, stages: List[str]) -> Dict[str, Any]:
        with self._lock:
            if self._active_kind is not None:
                raise RuntimeError(f"当前已有正在执行的任务（{self._active_kind}），请等待完成")
            jid = uuid.uuid4().hex[:10]
            job = {
                "id": jid,
                "kind": kind,
                "title": title,
                "status": "running",
                "stage_index": 0,
                "stages": stages,
                "stage_text": stages[0] if stages else "",
                "logs": [],
                "result": {},
                "error": "",
                "started_at": time.time(),
                "finished_at": None,
            }
            self._jobs[jid] = job
            self._active_kind = kind
            return dict(job)

    def update(self, jid: str, **kwargs: Any) -> None:
        with self._lock:
            job = self._jobs[jid]
            job.update(kwargs)
            if "stage_index" in kwargs and "stage_text" not in kwargs:
                idx = kwargs["stage_index"]
                if 0 <= idx < len(job["stages"]):
                    job["stage_text"] = job["stages"][idx]

    def append_log(self, jid: str, line: str) -> None:
        with self._lock:
            job = self._jobs[jid]
            job["logs"].append(line)
            if len(job["logs"]) > 500:
                job["logs"] = job["logs"][-500:]

    def finish(self, jid: str, ok: bool, result: Optional[Dict[str, Any]] = None, error: str = "") -> None:
        with self._lock:
            job = self._jobs[jid]
            job["status"] = "succeeded" if ok else "failed"
            job["finished_at"] = time.time()
            if result is not None:
                job["result"] = result
            if error:
                job["error"] = error
            if ok and job["stages"]:
                job["stage_index"] = len(job["stages"]) - 1
                job["stage_text"] = job["stages"][-1]
            self._active_kind = None

    def get(self, jid: str) -> Optional[Dict[str, Any]]:
        with self._lock:
            job = self._jobs.get(jid)
            if not job:
                return None
            return {
                **job,
                "logs": list(job["logs"]),
                "elapsed_s": round((job["finished_at"] or time.time()) - job["started_at"], 1),
            }


JOBS = JobManager()


def _run_streamed(cmd: List[str], jid: str, env: Optional[Dict[str, str]] = None, on_line=None) -> int:
    proc = subprocess.Popen(
        cmd,
        cwd=str(ROOT),
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        errors="replace",
        bufsize=1,
        creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0) if os.name == "nt" else 0,
    )
    assert proc.stdout is not None
    for raw_line in proc.stdout:
        line = raw_line.rstrip("\r\n")
        JOBS.append_log(jid, line)
        if on_line:
            on_line(line)
    return proc.wait()


def start_build_job(proposed_values: Dict[str, Any], targets: List[str]) -> Dict[str, Any]:
    # Pre-validate before spawning thread
    _, auto_chips, _, warnings = compute_header_updates(proposed_values)
    chosen = [c for c in targets if c in ("f103", "h750")]
    if not chosen:
        chosen = auto_chips if auto_chips else ["f103", "h750"]

    stages = ["校验并写入参数头文件", "ARM 交叉编译固件", "校验产物哈希与容量", "编译完成"]
    job = JOBS.create("build", f"编译固件 ({', '.join(c.upper() for c in chosen)})", stages)
    jid = job["id"]

    def worker() -> None:
        try:
            JOBS.append_log(jid, f"[1/3] 校验并写入参数（目标芯片: {', '.join(chosen)}）...")
            affected, diffs, warn_list = write_header_updates(proposed_values)
            if diffs:
                for d in diffs:
                    JOBS.append_log(jid, f"已更新头文件: {d['file']}")
            else:
                JOBS.append_log(jid, "头文件参数无新增改动，直接重新编译选定目标。")
            for w in warn_list:
                JOBS.append_log(jid, f"[注意] {w}")

            JOBS.update(jid, stage_index=1)
            env = _build_env()
            cmake_bin = shutil.which("cmake", path=env.get("PATH")) or "cmake"
            if not (BUILD_DIR / "build.ninja").exists():
                JOBS.append_log(jid, "未检测到 CMake 配置，正在初始化 preset dart ...")
                rc = _run_streamed([cmake_bin, "--preset", "dart"], jid, env=env)
                if rc != 0:
                    raise RuntimeError(f"CMake 配置失败（退出码 {rc}）")

            cmake_targets = [f"dart_{c}" for c in chosen]
            cmd = [cmake_bin, "--build", str(BUILD_DIR), "--target", *cmake_targets]
            JOBS.append_log(jid, f"[2/3] 执行: {' '.join(cmd)}")
            rc = _run_streamed(cmd, jid, env=env)
            if rc != 0:
                raise RuntimeError(f"固件编译失败（退出码 {rc}），请展开日志查看详情")

            JOBS.update(jid, stage_index=2)
            JOBS.append_log(jid, "[3/3] 校验 manifest.json 与 Flash 容量...")
            manifests = read_manifests()
            for c in chosen:
                info = manifests[c]
                if not info["ready"]:
                    raise RuntimeError(f"{c.upper()} 产物校验失败（manifest.json 与 bin 不匹配）")
                if info["flash_bytes"] > info["flash_limit"]:
                    raise RuntimeError(f"{c.upper()} 固件超出 Flash 上限")
                JOBS.append_log(
                    jid,
                    f"OK {c.upper()}: {info['flash_bytes']} / {info['flash_limit']} B | sha256={info['sha256'][:12]}",
                )

            JOBS.finish(
                jid,
                True,
                result={
                    "targets": chosen,
                    "affected": affected,
                    "manifests": manifests,
                    "warnings": warn_list or warnings,
                },
            )
        except Exception as exc:
            JOBS.append_log(jid, f"[ERROR] {exc}")
            JOBS.finish(jid, False, error=str(exc))

    threading.Thread(target=worker, daemon=True).start()
    return job


def start_flash_job(chip: str, restore_path: Optional[str] = None) -> Dict[str, Any]:
    if chip not in ("f103", "h750"):
        raise ValueError("芯片参数必须为 f103 或 h750")

    paths = _tool_paths()
    h750_backend = "dfu_util"
    if chip == "f103":
        if not paths["openocd"] or not Path(paths["openocd"]).exists():
            raise RuntimeError(f"未找到 OpenOCD：{paths['openocd'] or '未配置 DART_OPENOCD'}")
        stages = ["连接 DartDAP 并整片双备份", "擦除并烧录 64KB 固件", "全片回读校验", "串口 STATUS 自检与完成"]
        title = "回滚 F103 固件" if restore_path else "烧录 F103 控制板"
    else:
        if paths["dfu_util"] and Path(paths["dfu_util"]).exists():
            h750_backend = "dfu_util"
        elif paths["stm32_programmer_cli"] and Path(paths["stm32_programmer_cli"]).exists():
            h750_backend = "stm32_cli"
        else:
            raise RuntimeError("未找到 H750 DFU 烧录工具（dfu-util 或 STM32_Programmer_CLI）")
        stages = ["连接 DFU 并整片双备份 (128KB)", "写入固件至 H750 Flash", "全片回读校验 (128KB)", "烧录完成（请按 RST 重启）"]
        title = "回滚 H750 固件" if restore_path else "烧录 H750 视觉板"

    if restore_path:
        rp = Path(restore_path).resolve()
        if not rp.exists() or not str(rp).startswith(str(BACKUP_ROOT.resolve())):
            raise ValueError("回滚文件必须位于固件备份目录中且存在")

    job = JOBS.create(f"flash_{chip}", title, stages)
    jid = job["id"]

    def worker() -> None:
        pass_seen = False
        backup_dir = ""

        def parse_line(line: str) -> None:
            nonlocal pass_seen, backup_dir
            if line.startswith("BACKUP_DIR:"):
                backup_dir = line.split(":", 1)[1].strip()
            if chip == "h750":
                if "original_again exit 0" in line:
                    JOBS.update(jid, stage_index=1)
                elif "program exit 0" in line:
                    JOBS.update(jid, stage_index=2)
            if line.startswith("PASS:"):
                pass_seen = True

        try:
            if chip == "f103":
                cmd = [
                    sys.executable,
                    str(TOOLS_DIR / "flash_f103.py"),
                    "--openocd", paths["openocd"],
                    "--build-dir", str(BUILD_DIR),
                ]
                if paths["openocd_scripts"] and Path(paths["openocd_scripts"]).exists():
                    cmd += ["--scripts", paths["openocd_scripts"]]
            elif h750_backend == "dfu_util":
                cmd = [
                    sys.executable,
                    str(TOOLS_DIR / "flash_h750_dfutil.py"),
                    "--dfu-util", paths["dfu_util"],
                    "--build-dir", str(BUILD_DIR),
                ]
            else:
                cmd = [
                    sys.executable,
                    str(TOOLS_DIR / "flash_h750.py"),
                    "--cli", paths["stm32_programmer_cli"],
                ]
            if restore_path:
                cmd += ["--restore", restore_path]
            else:
                cmd += ["--program"]

            JOBS.append_log(jid, f"启动安全烧录脚本（自动整片备份 + 回读校验）...")
            rc = _run_streamed(cmd, jid, on_line=parse_line)
            if rc != 0 or not pass_seen:
                raise RuntimeError("烧录脚本未返回 PASS 校验通过标记，请检查连接与日志（未破坏备份）")

            status_text = ""
            if chip == "f103":
                JOBS.update(jid, stage_index=3)
                usb = detect_usb_devices(force=True)
                if usb.get("f103_com"):
                    JOBS.append_log(jid, f"正在通过 {usb['f103_com']} (115200) 查询 F103 STATUS ...")
                    status_text = query_f103_status(usb["f103_com"])
                    if status_text:
                        for ln in status_text.splitlines():
                            JOBS.append_log(jid, f"  [STATUS] {ln}")
                    else:
                        JOBS.append_log(jid, "串口暂未返回 STATUS（可能被其他串口工具占用，不影响烧录结果）。")

            JOBS.finish(
                jid,
                True,
                result={
                    "chip": chip,
                    "backup_dir": backup_dir,
                    "status_text": status_text,
                    "restored": bool(restore_path),
                    "backups": list_backups(),
                },
            )
        except Exception as exc:
            JOBS.append_log(jid, f"[ERROR] {exc}")
            JOBS.finish(jid, False, error=str(exc))

    threading.Thread(target=worker, daemon=True).start()
    return job


# ────────────────────────── Presets Storage ──────────────────────────

def list_presets() -> List[Dict[str, Any]]:
    if not PRESET_DIR.exists():
        return []
    out: List[Dict[str, Any]] = []
    for p in sorted(PRESET_DIR.glob("*.json"), key=lambda x: x.stat().st_mtime, reverse=True):
        try:
            data = json.loads(p.read_text(encoding="utf-8"))
            out.append({
                "name": data.get("name", p.stem),
                "saved_at": data.get("saved_at", ""),
                "values": data.get("values", {}),
            })
        except Exception:
            continue
    return out


def save_preset(name: str, values: Dict[str, Any]) -> Dict[str, Any]:
    safe = re.sub(r"[^0-9A-Za-z_\-\u4e00-\u9fff]+", "_", name.strip()).strip("_")
    if not safe:
        raise ValueError("预设名称不能为空")
    PRESET_DIR.mkdir(parents=True, exist_ok=True)
    record = {
        "name": name.strip(),
        "saved_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "values": values,
    }
    (PRESET_DIR / f"{safe}.json").write_text(
        json.dumps(record, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    return record


# ────────────────────────── HTTP Request Handler ──────────────────────────

class TunerHandler(BaseHTTPRequestHandler):
    def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
        # Keep console output crisp and quiet
        return

    def _send_json(self, payload: Any, code: int = HTTPStatus.OK) -> None:
        raw = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def _send_file(self, path: Path, content_type: Optional[str] = None) -> None:
        if not path.exists() or not path.is_file():
            self.send_error(HTTPStatus.NOT_FOUND)
            return
        data = path.read_bytes()
        ctype = content_type or mimetypes.guess_type(str(path))[0] or "application/octet-stream"
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _read_json_body(self) -> Dict[str, Any]:
        length = int(self.headers.get("Content-Length", "0") or "0")
        if length <= 0 or length > 2_000_000:
            return {}
        raw = self.rfile.read(length)
        return json.loads(raw.decode("utf-8"))

    def do_GET(self) -> None:
        parsed = urllib.parse.urlparse(self.path)
        path = parsed.path
        try:
            if path == "/" or path == "/index.html":
                self._send_file(UI_HTML, "text/html; charset=utf-8")
                return
            if path.startswith("/assets/"):
                name = Path(path[len("/assets/"):]).name
                self._send_file(ASSETS_DIR / name)
                return
            if path == "/api/state":
                tools = _tool_paths()
                self._send_json({
                    "categories": CATEGORIES,
                    "parameters": PARAMETERS,
                    "values": read_current_values(),
                    "manifests": read_manifests(),
                    "presets": list_presets(),
                    "backups": list_backups(),
                    "backup_root": str(BACKUP_ROOT),
                    "tools": {
                        "arm_gcc": bool(tools["arm_gcc_bin"] and Path(tools["arm_gcc_bin"]).exists()),
                        "openocd": bool(tools["openocd"] and Path(tools["openocd"]).exists()),
                        "dfu_util": bool(
                            (tools["dfu_util"] and Path(tools["dfu_util"]).exists())
                            or (tools["stm32_programmer_cli"] and Path(tools["stm32_programmer_cli"]).exists())
                        ),
                        "stm32_programmer_cli": bool(
                            tools["stm32_programmer_cli"] and Path(tools["stm32_programmer_cli"]).exists()
                        ),
                    },
                })
                return
            if path == "/api/usb":
                force = "force=1" in parsed.query
                self._send_json(detect_usb_devices(force=force))
                return
            if path == "/api/backups":
                self._send_json({"backups": list_backups()})
                return
            if path.startswith("/api/job/"):
                jid = path[len("/api/job/"):]
                job = JOBS.get(jid)
                if not job:
                    self._send_json({"error": "任务不存在"}, HTTPStatus.NOT_FOUND)
                else:
                    self._send_json(job)
                return
            self.send_error(HTTPStatus.NOT_FOUND)
        except Exception as exc:
            self._send_json({"error": str(exc)}, HTTPStatus.INTERNAL_SERVER_ERROR)

    def do_POST(self) -> None:
        parsed = urllib.parse.urlparse(self.path)
        path = parsed.path
        try:
            body = self._read_json_body()
            if path == "/api/preview":
                values = body.get("values", {})
                _, affected, diffs, warnings = compute_header_updates(values)
                self._send_json({
                    "ok": True,
                    "affected": affected,
                    "diffs": diffs,
                    "warnings": warnings,
                })
                return
            if path == "/api/build":
                values = body.get("values", {})
                targets = body.get("targets", [])
                job = start_build_job(values, targets)
                self._send_json({"ok": True, "job": job})
                return
            if path == "/api/flash":
                chip = body.get("chip", "")
                restore = body.get("restore")
                job = start_flash_job(chip, restore_path=restore)
                self._send_json({"ok": True, "job": job})
                return
            if path == "/api/presets/save":
                name = body.get("name", "")
                values = body.get("values", {})
                rec = save_preset(name, values)
                self._send_json({"ok": True, "preset": rec, "presets": list_presets()})
                return
            if path == "/api/status_query":
                com = body.get("com", "")
                if not com:
                    com = detect_usb_devices(force=True).get("f103_com", "")
                text = query_f103_status(com)
                self._send_json({"ok": bool(text), "com": com, "text": text})
                return
            self.send_error(HTTPStatus.NOT_FOUND)
        except ValueError as exc:
            self._send_json({"ok": False, "error": str(exc)}, HTTPStatus.BAD_REQUEST)
        except Exception as exc:
            self._send_json({"ok": False, "error": str(exc)}, HTTPStatus.INTERNAL_SERVER_ERROR)


def _find_free_port(preferred: int = 8765) -> int:
    for port in (preferred, 0):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            try:
                s.bind(("127.0.0.1", port))
                return s.getsockname()[1]
            except OSError:
                continue
    return 0


def _launch_desktop_window(url: str) -> None:
    if os.name == "nt":
        candidates = [
            Path(r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"),
            Path(r"C:\Program Files\Microsoft\Edge\Application\msedge.exe"),
            Path(r"C:\Program Files\Google\Chrome\Application\chrome.exe"),
            Path(r"C:\Program Files (x86)\Google\Chrome\Application\chrome.exe"),
        ]
        for exe in candidates:
            if exe.exists():
                subprocess.Popen(
                    [str(exe), f"--app={url}", "--window-size=1260,860"],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
                return
    if sys.platform == "darwin":
        try:
            subprocess.Popen(["open", url], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            return
        except OSError:
            pass
    webbrowser.open(url)


def main() -> None:
    parser = argparse.ArgumentParser(description="DART 固件参数调节、编译与烧录工作台")
    parser.add_argument("--port", type=int, default=8765, help="本地监听端口（默认 8765，占用时自动换端口）")
    parser.add_argument("--no-browser", action="store_true", help="仅启动服务，不自动打开窗口")
    args = parser.parse_args()

    port = _find_free_port(args.port)
    server = ThreadingHTTPServer(("127.0.0.1", port), TunerHandler)
    url = f"http://127.0.0.1:{port}/"
    print(f"DART 参数工作台已启动: {url}", flush=True)
    print("按 Ctrl+C 退出服务。", flush=True)

    if not args.no_browser:
        threading.Timer(0.35, _launch_desktop_window, args=(url,)).start()

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
