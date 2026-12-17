"""Packaging tests with synthetic weights only; never treat these as real models."""
import contextlib
import io
import tempfile
import unittest
from pathlib import Path

import pack_voice_assets as p


class PackTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.asr = self.root / "asr"
        self.asr.mkdir()
        for name in ("encoder.int8.onnx", "decoder.onnx", "joiner.int8.onnx", "tokens.txt"):
            (self.asr / name).write_bytes(("fixture " + name).encode())
        (self.asr / "encoder.int8.onnx.data").write_bytes(b"external weight fixture")
        self.vad = self.root / "silero_vad.onnx"
        self.vad.write_bytes(b"vad fixture")
        self.tiny = self.root / "tiny"
        (self.tiny / "src/tiny_voca_vi").mkdir(parents=True)
        (self.tiny / "src/tiny_voca_vi/g2p.py").write_text("# fixture")
        (self.tiny / "models").mkdir()
        (self.tiny / "models/tiny-voca-v0.2.2.onnx").write_bytes(b"tts fixture")
        (self.tiny / "LICENSE").write_text("fixture only")
        self.target = self.root / "agent"
        self.python = self.root / "fake-python"
        self.python.write_text("#!/bin/sh\nif [ \"$1\" = -m ]; then\n"
                               "printf '%s\\n' 'numpy==1.26.4' 'onnxruntime==1.20.1' "
                               "'sherpa-onnx==1.12.0' 'sounddevice==0.5.1' "
                               "'tiny-voca-vi @ file:///old'\nelse echo 3.10.12; fi\n")
        self.python.chmod(0o755)
        self.args = ["--target", str(self.target), "--asr-dir", str(self.asr),
                     "--vad-model", str(self.vad), "--tinyvoca-root", str(self.tiny),
                     "--voice-python", str(self.python)]

    def run_pack(self):
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            return self.invoke(self.args)

    def invoke(self, args):
        from unittest.mock import patch
        with patch("sys.argv", ["pack_voice_assets.py", *args]):
            return p.main()

    def test_pack_and_verify(self):
        self.assertEqual(self.run_pack(), 0)
        self.assertEqual(self.run_pack(), 0)
        report = p.verify(self.target)
        self.assertEqual(report["python_version"], "3.10.12")
        self.assertIn("models/zipformer/encoder.int8.onnx.data", report["files"])
        self.assertNotIn("file://", (self.target / "requirements.txt").read_text())
        self.assertIn("vendor/tiny-voca-vi/LICENSE", report["files"])

    def test_missing_source_does_not_import(self):
        self.vad.unlink()
        self.assertEqual(self.run_pack(), 1)
        self.assertFalse((self.target / p.MANIFEST).exists())

    def test_refuse_overwrite_and_detect_corruption(self):
        self.assertEqual(self.run_pack(), 0)
        dst = self.target / "models/vad/silero_vad.onnx"
        dst.write_bytes(b"changed")
        self.assertEqual(self.run_pack(), 1)
        self.assertEqual(dst.read_bytes(), b"changed")
        with self.assertRaises(ValueError):
            p.verify(self.target)

    def test_reject_lfs_pointer(self):
        self.vad.write_text("version https://git-lfs.github.com/spec/v1\n")
        self.assertEqual(self.run_pack(), 1)
        self.assertFalse((self.target / p.MANIFEST).exists())


if __name__ == "__main__":
    unittest.main()
