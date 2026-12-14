"""Exercise CLI error codes and output preservation using disposable files."""
import pathlib
import subprocess
import sys
import tempfile

binary = str(pathlib.Path(sys.argv[1]).resolve())


def run(code, *args):
    result = subprocess.run([binary, *map(str, args)], capture_output=True, text=True)
    if result.returncode != code:
        raise AssertionError((args, result.returncode, result.stdout, result.stderr))
    return result


with tempfile.TemporaryDirectory(prefix="rs16_cli_") as directory:
    root = pathlib.Path(directory)
    source = root / "source.mcap"
    source.write_bytes(b"not an MCAP")
    output = root / "result"
    output.mkdir()
    marker = output / "keep.txt"
    marker.write_text("existing output must survive")
    run(0, "--help")
    run(3, "--inspect", "--input", root / "missing.mcap")
    run(3, "--inspect", "--input", source)
    run(2, "--input", source, "--output", source)
    run(2, "--input", source, "--output", output)
    run(4, "--input", source, "--output", root / "missing_parent" / "new")
    run(3, "--input", source, "--output", root / "new")
    assert not (root / "new").exists()
    assert marker.read_text() == "existing output must survive"
    assert source.read_bytes() == b"not an MCAP"
print("CLI error codes and no-overwrite checks passed")
