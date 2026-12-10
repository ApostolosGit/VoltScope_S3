"""Compile the exact pure storage policy extracted from the sketch (host g++)."""
from pathlib import Path
import tempfile
import subprocess
import shutil
root = Path(__file__).resolve().parent
src = (root.parent / 'VoltScope_S3_V15.ino').read_text(encoding='utf-8')
a = src.index('// Πολιτική αποθήκευσης offline:')
b = src.index('\nclass PackedSink', a)
policy = src[a:b]
with tempfile.TemporaryDirectory() as tmp:
    p = Path(tmp)
    (p / 'storage_policy.inc').write_text(policy, encoding='utf-8')
    shutil.copyfile(root / 'storage_test.cpp', p / 'test.cpp')
    binary = p / 'storage_test'
    subprocess.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror', str(p / 'test.cpp'), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
