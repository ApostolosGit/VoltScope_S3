"""Compile the exact RMS classifier from the sketch (host g++ required)."""
from pathlib import Path
import tempfile
import subprocess
import shutil

root = Path(__file__).resolve().parent
src = (root.parent / 'VoltScope_S3_V13.ino').read_text(encoding='utf-8')
a = src.index('constexpr float LOSS_ENTER=')
b = src.index('inline const char* name', a)
classifier = src[a:b]
with tempfile.TemporaryDirectory() as tmp:
    p = Path(tmp)
    (p / 'classifier.inc').write_text(classifier, encoding='utf-8')
    shutil.copyfile(root / 'classifier_test.cpp', p / 'test.cpp')
    binary = p / 'classifier_test'
    subprocess.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror', str(p / 'test.cpp'), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
