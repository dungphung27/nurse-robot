#!/usr/bin/env python3
"""Import the exact local models and portable pip pins; never download/push."""
import argparse
import hashlib
import json
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent
REQUIRED = (
    "models/zipformer/encoder.int8.onnx",
    "models/zipformer/decoder.onnx",
    "models/zipformer/joiner.int8.onnx",
    "models/zipformer/tokens.txt",
    "models/vad/silero_vad.onnx",
    "models/tinyvoca/tiny-voca-v0.2.2.onnx",
    "requirements.txt",
)
MANIFEST = "voice_assets_manifest.json"


def file_record(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1024 * 1024), b""):
            h.update(block)
    return {"bytes": path.stat().st_size, "sha256": h.hexdigest()}


def check_file(path):
    if not path.is_file() or path.stat().st_size == 0:
        raise ValueError(f"Thiếu hoặc rỗng: {path}")
    with path.open("rb") as f:
        if f.read(80).startswith(b"version https://git-lfs.github.com/spec/v1"):
            raise ValueError(f"Chỉ có Git LFS pointer, chưa tải dữ liệu thật: {path}")


def copy_file(src, dst):
    check_file(src)
    dst.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(src, dst)


def copy_notices(src, dst):
    if not src.is_dir():
        return
    for path in src.iterdir():
        if path.is_file() and path.name.lower().startswith(
            ("license", "licence", "copying", "notice", "readme", "model_card", "model-card")
        ):
            copy_file(path, dst / path.name)


def copy_model(src, dst):
    copy_file(src, dst)
    # Preserve customary external-data sidecars belonging to this exact model.
    for path in src.parent.iterdir():
        if not path.is_file() or path == src:
            continue
        if path.name.startswith(src.name + ".") or path.name in (
            src.stem + ".data", src.stem + ".bin", src.stem + "_data"
        ):
            copy_file(path, dst.parent / path.name)


def norm(name):
    return re.sub(r"[-_.]+", "-", name).lower()


def portable_requirements(python, tiny_root):
    # Use old venv, not system pip. Never record direct URLs or local paths.
    result = subprocess.run([str(python), "-m", "pip", "freeze", "--local"],
                            check=True, capture_output=True, text=True)
    pins = {}
    for line in result.stdout.splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("-e "):
            if Path(line[3:].strip()).expanduser().resolve() == tiny_root:
                continue
            # pip may encode an installed TinyVoca VCS editable in a freeze.
            if norm(line.rsplit("#egg=", 1)[-1]) == "tiny-voca-vi":
                continue
            raise ValueError("Venv có editable package khác TinyVoca; cần chuyển thành dependency portable.")
        name = re.split(r"==|\s+@\s+", line, maxsplit=1)[0]
        if norm(name) in ("tiny-voca-vi", "tinyvoca-vi", "tiny-voca", "tinyvoca"):
            continue
        m = re.fullmatch(r"([A-Za-z0-9_.-]+)==([A-Za-z0-9.!+_-]+)", line)
        if not m:
            raise ValueError(f"Dependency không phải version pin: {name if re.fullmatch(r'[A-Za-z0-9_.-]+', name) else '(local/URL)'}")
        pins[norm(m.group(1))] = line
    missing = {"numpy", "sherpa-onnx", "sounddevice"} - pins.keys()
    if not {"onnxruntime", "onnxruntime-gpu"} & pins.keys():
        missing.add("onnxruntime")
    if missing:
        raise ValueError("Thiếu dependencies trong venv: " + ", ".join(sorted(missing)))
    version = subprocess.check_output(
        [str(python), "-c", "import sys; print('.'.join(map(str,sys.version_info[:3])))"], text=True
    ).strip()
    if not re.fullmatch(r"\d+\.\d+\.\d+", version):
        raise ValueError("Không xác định được Python version của venv cũ")
    return version, "# Exported from working audio venv (Python " + version + ")\n# TinyVoca is vendored in vendor/tiny-voca-vi/src.\n" + "\n".join(pins[k] for k in sorted(pins)) + "\n"


def inventory(root):
    paths = [p for folder in ("models", "vendor") for p in (root / folder).rglob("*") if p.is_file()]
    paths.append(root / "requirements.txt")
    return {p.relative_to(root).as_posix(): file_record(p) for p in sorted(paths)}


def verify(root):
    for rel in REQUIRED:
        check_file(root / rel)
    g2p = root / "vendor/tiny-voca-vi/src/tiny_voca_vi"
    if not ((g2p / "g2p.py").is_file() or (g2p / "g2p/__init__.py").is_file()):
        raise ValueError("Thiếu module TinyVoca g2p")
    report = json.loads((root / MANIFEST).read_text())
    for rel, expected in report["files"].items():
        p = root / rel
        if Path(rel).is_absolute() or ".." in Path(rel).parts:
            raise ValueError("Invalid manifest path")
        if file_record(p) != expected:
            raise ValueError(f"SHA256/size mismatch: {rel}")
    if not set(REQUIRED).issubset(report["files"]):
        raise ValueError("Manifest thiếu file bắt buộc.")
    print(f"Voice assets OK: {len(report['files'])} files, "
          f"{sum(x['bytes'] for x in report['files'].values())/2**20:.2f} MiB")
    return report


def pack(args):
    root = args.target.expanduser().resolve()
    asr = args.asr_dir.expanduser().resolve()
    vad = args.vad_model.expanduser().resolve()
    tiny = args.tinyvoca_root.expanduser().resolve()
    tts = args.tts_model.expanduser().resolve() if args.tts_model else tiny / "models/tiny-voca-v0.2.2.onnx"
    python = args.voice_python.expanduser().absolute()
    version, req = portable_requirements(python, tiny)
    root.mkdir(parents=True, exist_ok=True)
    # Stage on the same filesystem, verify the complete set before merging.
    with tempfile.TemporaryDirectory(prefix=".voice-pack-", dir=root) as tmp:
        stage = Path(tmp)
        for filename in ("encoder.int8.onnx", "decoder.onnx", "joiner.int8.onnx", "tokens.txt"):
            copy_model(asr / filename, stage / "models/zipformer" / filename)
        copy_notices(asr, stage / "models/zipformer")
        copy_model(vad, stage / "models/vad/silero_vad.onnx")
        copy_notices(vad.parent, stage / "models/vad")
        copy_model(tts, stage / "models/tinyvoca/tiny-voca-v0.2.2.onnx")
        copy_notices(tts.parent, stage / "models/tinyvoca")
        vendor = stage / "vendor/tiny-voca-vi"
        shutil.copytree(tiny / "src", vendor / "src", ignore=shutil.ignore_patterns(
            "__pycache__", "*.pyc", ".git", "*.egg-info", ".pytest_cache"
        ))
        copy_notices(tiny, vendor)
        for name in ("pyproject.toml", "setup.py", "setup.cfg", "requirements.txt", "MANIFEST.in"):
            if (tiny / name).is_file():
                copy_file(tiny / name, vendor / name)
        (stage / "requirements.txt").write_text(req)
        for rel in REQUIRED:
            check_file(stage / rel)
        files = inventory(stage)
        report = {"schema_version": 1, "python_version": version, "files": files}
        (stage / MANIFEST).write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n")
        verify(stage)
        # Check every destination before any import; don't overwrite changed files.
        for p in (p for p in stage.rglob("*") if p.is_file()):
            dst = root / p.relative_to(stage)
            if any(q.is_symlink() for q in (dst, *dst.parents) if q != root.parent):
                raise ValueError(f"Không ghi qua symbolic link: {dst}")
            if dst.exists() and (not dst.is_file() or file_record(dst) != file_record(p)):
                raise ValueError(f"Đã có file khác nội dung: {dst}; hãy sao lưu/đổi tên trước.")
        for folder in ("models", "vendor"):
            shutil.copytree(stage / folder, root / folder, dirs_exist_ok=True)
        shutil.copy2(stage / "requirements.txt", root / "requirements.txt")
        shutil.copy2(stage / MANIFEST, root / MANIFEST)
    verify(root)
    print("Đã copy model thật, TinyVoca source và version pins. Không sửa/xóa workspace cũ.")
    print("Kiểm tra LICENSE/điều kiện phân phối của model và TinyVoca trước khi push GitHub.")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--target", type=Path, default=ROOT)
    p.add_argument("--asr-dir", type=Path, default=Path("~/zipformer_ws/model"))
    p.add_argument("--vad-model", type=Path, default=Path("~/tinyvoca_ws/models/silero_vad.onnx"))
    p.add_argument("--tinyvoca-root", type=Path, default=Path("~/tinyvoca_ws/tiny-voca-vi"))
    p.add_argument("--tts-model", type=Path)
    p.add_argument("--voice-python", type=Path, default=Path("~/tinyvoca_ws/venv/bin/python"))
    p.add_argument("--verify", action="store_true")
    args = p.parse_args()
    try:
        if args.verify:
            verify(args.target.expanduser().resolve())
        else:
            pack(args)
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as exc:
        # Do not print pip stderr or direct package URLs (may contain credentials).
        print(f"PACK ERROR: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
