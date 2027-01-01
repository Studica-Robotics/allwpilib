#!/usr/bin/env python3
"""Regenerate the bundled Java SWIG bindings for the VMXPi vendordep.

The checked-in files under src/main/java/com/studica/vmx and
src/main/native/cpp/jni are generated from src/main/swig/vmxpiVendordep.i
against the VMXPi SDK headers. Install the exact SWIG version the bindings
were generated with (4.0.2); newer SWIG releases change Java method
signatures (for example size_t parameters become long).

Usage:
    VMXPI_SDK_DIR=/path/to/vmxpi python3 scripts/regenerate-swig.py
    python3 scripts/regenerate-swig.py --check
    SWIG=/path/to/swig-4.0.2 python3 scripts/regenerate-swig.py
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

PROJECT_DIR = Path(__file__).resolve().parent.parent
SWIG_DIR = PROJECT_DIR / "src" / "main" / "swig"
JAVA_DIR = PROJECT_DIR / "src" / "main" / "java" / "com" / "studica" / "vmx"
JNI_DIR = PROJECT_DIR / "src" / "main" / "native" / "cpp" / "jni"
WRAP_CPP = JNI_DIR / "vmxpiVendordepJAVA_wrap.cpp"
WRAP_H = JNI_DIR / "vmxpiVendordepJAVA_wrap.h"
REQUIRED_SWIG_VERSION = "4.0.2"

JNI_LOADER = """  private final static native void swig_module_init();

  static {
    try {
      System.loadLibrary("vmxpiVendordep");
    } catch (UnsatisfiedLinkError e) {
      try {
        System.loadLibrary("vmxpiVendordepd");
      } catch (UnsatisfiedLinkError e2) {
        e2.addSuppressed(e);
        ExceptionInInitializerError error =
            new ExceptionInInitializerError(
                "Unable to load the VMXPi native library (vmxpiVendordep or vmxpiVendordepd). "
                    + "Check that the vendordep JNI library is on java.library.path ("
                    + System.getProperty("java.library.path")
                    + "): "
                    + e2.getMessage());
        error.initCause(e2);
        throw error;
      }
    }
    swig_module_init();
  }
"""

DEFAULT_LOADER = """  private final static native void swig_module_init();
  static {
    swig_module_init();
  }
"""


def fail(message: str) -> "NoReturn":
    raise SystemExit(f"regenerate-swig: {message}")


def find_swig() -> str:
    swig = os.environ.get("SWIG") or shutil.which("swig")
    if not swig:
        fail(
            f"SWIG {REQUIRED_SWIG_VERSION} was not found. Set SWIG to its path or "
            "install it first."
        )
    result = subprocess.run(
        [swig, "-version"], capture_output=True, text=True, check=False
    )
    match = re.search(r"SWIG Version (\S+)", result.stdout + result.stderr)
    version = match.group(1) if match else "unknown"
    if version != REQUIRED_SWIG_VERSION:
        fail(
            f"SWIG {REQUIRED_SWIG_VERSION} is required to reproduce the checked-in "
            f"bindings (found {version} at {swig})."
        )
    return swig


def find_sdk_dir() -> Path:
    candidates = [
        os.environ.get("VMXPI_SDK_DIR"),
        "/home/linux/Downloads/vmxpi",
        "/usr/local",
        "/opt/vmxpi",
    ]
    for candidate in candidates:
        if candidate and (Path(candidate) / "VMXPi.h").is_file():
            return Path(candidate)
    fail(
        "VMXPi SDK not found. Point VMXPI_SDK_DIR at the directory containing "
        "VMXPi.h and libvmxpi_hal_cpp."
    )


def postprocess(java_out: Path) -> None:
    jni_java = java_out / "vmxpiVendordepJNI.java"
    text = jni_java.read_text()
    if DEFAULT_LOADER not in text:
        fail("could not find the SWIG-generated JNI module initializer")
    jni_java.write_text(text.replace(DEFAULT_LOADER, JNI_LOADER))

    subscriber = java_out / "IVMXTimestampedAHRSDataSubscriber.java"
    text = subscriber.read_text()
    annotation = '  @SuppressWarnings("this-escape")\n'
    for constructor in (
        "  protected IVMXTimestampedAHRSDataSubscriber(long cPtr, boolean cMemoryOwn) {\n",
        "  public IVMXTimestampedAHRSDataSubscriber() {\n",
    ):
        if constructor not in text:
            fail("could not find the generated director constructors to annotate")
        if annotation + constructor not in text:
            text = text.replace(constructor, annotation + constructor, 1)
    subscriber.write_text(text)


def generate(work_dir: Path) -> None:
    swig = find_swig()
    sdk_dir = find_sdk_dir()
    java_out = work_dir / "java"
    java_out.mkdir(parents=True)
    out_cpp = work_dir / WRAP_CPP.name
    command = [
        swig,
        "-c++",
        "-java",
        "-package",
        "com.studica.vmx",
        f"-I{sdk_dir}",
        f"-I{SWIG_DIR}",
        "-outdir",
        str(java_out),
        "-o",
        str(out_cpp),
        str(SWIG_DIR / "vmxpiVendordep.i"),
    ]
    subprocess.run(command, check=True)
    postprocess(java_out)


def compare_and_report(work_dir: Path, check_only: bool) -> int:
    generated_java = sorted((work_dir / "java").glob("*.java"))
    expected_java = sorted(JAVA_DIR.glob("*.java"))
    generated_names = {path.name for path in generated_java}
    expected_names = {path.name for path in expected_java}
    differences = 0

    for stale in sorted(expected_names - generated_names):
        print(f"stale generated file (not produced by SWIG): {stale}")
        differences += 1

    for source in generated_java:
        target = JAVA_DIR / source.name
        content = source.read_bytes()
        if not target.exists() or target.read_bytes() != content:
            print(f"{'would update' if not check_only else 'out of date'}: {target.relative_to(PROJECT_DIR)}")
            differences += 1
            if not check_only:
                target.write_bytes(content)

    for source, target in (
        (work_dir / WRAP_CPP.name, WRAP_CPP),
        (work_dir / WRAP_H.name, WRAP_H),
    ):
        content = source.read_bytes()
        if not target.exists() or target.read_bytes() != content:
            print(f"{'would update' if not check_only else 'out of date'}: {target.relative_to(PROJECT_DIR)}")
            differences += 1
            if not check_only:
                target.write_bytes(content)

    if check_only and differences:
        print(
            f"{differences} generated file(s) are out of date; run scripts/regenerate-swig.py."
        )
        return 1
    if not differences:
        print("VMXPi SWIG bindings are up to date.")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--check",
        action="store_true",
        help="verify the checked-in bindings without modifying them",
    )
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="vmxpi-swig-") as temp:
        work_dir = Path(temp)
        generate(work_dir)
        return compare_and_report(work_dir, args.check)


if __name__ == "__main__":
    sys.exit(main())
