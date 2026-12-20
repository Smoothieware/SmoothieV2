"""Check opt-in normalization of source paths embedded by the ARM compiler."""

import os
from pathlib import Path
import shlex
import shutil
import subprocess
import tempfile
import unittest


RAKEFILE = Path(__file__).resolve().parents[3] / "Firmware/Rakefile"


class ReproduciblePathsTests(unittest.TestCase):
    def compile_source(self, normalize):
        compiler = shutil.which("arm-none-eabi-gcc")
        self.assertIsNotNone(compiler)
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"], prefix="path with space ") as directory:
            root = Path(directory) / "Firmware"
            root.mkdir()
            shutil.copyfile(RAKEFILE, root / "Rakefile")
            (root / "probe.rake").write_text(
                'load "Rakefile"\ntask(:show_flags) { puts "MICROROS_FLAGS=#{CFLAGS}" }\n',
                encoding="utf-8")
            source = root / "source.c"
            source.write_text('const char *source_name = __FILE__;\n', encoding="utf-8")
            env = os.environ.copy()
            env["ARMTOOLS"] = str(Path(compiler).parent)
            env.pop("SMOOTHIE_NORMALIZE_SOURCE_PATH", None)
            env.pop("MICROROS", None)
            if normalize:
                env["SMOOTHIE_NORMALIZE_SOURCE_PATH"] = "1"
            result = subprocess.run(["rake", "-f", "probe.rake", "show_flags"], cwd=root,
                                    env=env, text=True, capture_output=True, check=False)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            line = next(line for line in result.stdout.splitlines() if line.startswith("MICROROS_FLAGS="))
            flags = shlex.split(line.removeprefix("MICROROS_FLAGS="))
            obj = root / "source.o"
            result = subprocess.run([compiler, *flags, "-c", str(source), "-o", str(obj)],
                                    cwd=root, env=env, text=True, capture_output=True, check=False)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            return obj.read_bytes(), str(root).encode()

    def test_opt_in_normalizes_absolute_source_paths_in_arm_object(self):
        content, root = self.compile_source(normalize=True)
        self.assertIn(b"/smoothie/Firmware/source.c", content)
        self.assertNotIn(root, content)

    def test_default_keeps_existing_source_path_in_arm_object(self):
        content, root = self.compile_source(normalize=False)
        self.assertIn(root + b"/source.c", content)


if __name__ == "__main__":
    unittest.main()
