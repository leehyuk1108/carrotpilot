import re
import subprocess
from pathlib import Path

LAUNCH = Path(__file__).resolve().parents[3] / "launch_chffrplus.sh"


def _launch_source() -> str:
  return LAUNCH.read_text()


def _build_sources_script() -> str:
  source = _launch_source()
  block = re.search(r"^BUILD_IGNORED_PATHS=\(.*?^\)\n\nfunction build_sources \{.*?^\}\n", source, re.S | re.M)
  assert block is not None
  return block.group(0)


def _git(repo: Path, *args: str) -> None:
  subprocess.run(["git", *args], cwd=repo, check=True, capture_output=True)


def _fingerprint(repo: Path) -> str:
  script = "set -o pipefail\n" + _build_sources_script() + "build_sources | sha256sum\n"
  result = subprocess.run(["bash", "-c", script], cwd=repo, check=True, capture_output=True, text=True)
  return result.stdout.split()[0]


def _write(repo: Path, path: str, text: str) -> None:
  target = repo / path
  target.parent.mkdir(parents=True, exist_ok=True)
  target.write_text(text)


def _commit(repo: Path, message: str) -> None:
  _git(repo, "add", "-A")
  _git(repo, "-c", "user.email=t@t", "-c", "user.name=t", "commit", "-qm", message)


def test_web_doc_and_note_updates_keep_the_build_stamp(tmp_path):
  # 2026-12-21 13:12: a web-only update made the next boot run a full SCons pass (14 s) with nothing to build.
  repo = tmp_path
  _git(repo, "init", "-q")
  for path in ("openpilot/common/params.cc", "openpilot/selfdrive/carrot/web/js/app.js",
               "openpilot/selfdrive/carrot/server/app.py", "openpilot/selfdrive/carrot/update_notes.json",
               "openpilot/tools/carrot_remote/worker/index.js", "docs/user/ko/guide.md",
               "openpilot/selfdrive/modeld/SConscript"):
    _write(repo, path, "v1\n")
  _commit(repo, "base")
  base = _fingerprint(repo)

  for path in ("openpilot/selfdrive/carrot/web/js/app.js", "openpilot/selfdrive/carrot/server/app.py",
               "openpilot/selfdrive/carrot/update_notes.json", "openpilot/tools/carrot_remote/worker/index.js",
               "docs/user/ko/guide.md"):
    _write(repo, path, "v2\n")
  _write(repo, "openpilot/selfdrive/carrot/web/js/new.js", "untracked\n")
  assert _fingerprint(repo) == base   # uncommitted
  _commit(repo, "web and docs only")
  assert _fingerprint(repo) == base   # a new commit touching only them


def test_build_sources_still_change_the_stamp(tmp_path):
  repo = tmp_path
  _git(repo, "init", "-q")
  _write(repo, "openpilot/common/params.cc", "v1\n")
  _write(repo, "openpilot/selfdrive/carrot/web/js/app.js", "v1\n")
  _commit(repo, "base")
  base = _fingerprint(repo)

  _write(repo, "openpilot/common/params.cc", "v2\n")
  edited = _fingerprint(repo)
  assert edited != base                       # an uncommitted edit, by content
  _commit(repo, "source")
  committed = _fingerprint(repo)
  assert committed not in (base, edited)      # committed
  _write(repo, "openpilot/common/new.h", "x\n")
  assert _fingerprint(repo) != committed      # a new untracked file among the sources
  (repo / "openpilot/common/new.h").unlink()
  _write(repo, "tinygrad_repo/README.md", "x\n")
  assert _fingerprint(repo) != committed      # Markdown outside the listed folders counts: modeld depends on tinygrad_repo


def test_a_new_file_in_an_untracked_folder_changes_the_stamp(tmp_path):
  # Codex review 2026-12-21: with untracked folders listed by name only, a second source in one went unnoticed.
  repo = tmp_path
  _git(repo, "init", "-q")
  _write(repo, "opendbc_repo/opendbc/dbc/generator/SConscript", "v1\n")
  _commit(repo, "base")
  _write(repo, "opendbc_repo/opendbc/dbc/generator/newdir/a.dbc", "a\n")
  first = _fingerprint(repo)
  _write(repo, "opendbc_repo/opendbc/dbc/generator/newdir/b.dbc", "b\n")
  assert _fingerprint(repo) != first


def test_the_build_stamp_is_written_after_the_model_stamps():
  # Codex review 2026-12-21: .build_stamp is an untracked file the stamp counts; written after the stamp, the next boot
  # never matched.
  source = _launch_source()
  start = source.index('if ! run_startup_command ./build.py; then')
  block = source[start:source.index('params_check.py', start)]
  assert block.index('.build_stamp"') < block.index('write_stamp "$BUILD_STAMP" build_inputs')


def test_build_inputs_use_the_filtered_sources():
  source = _launch_source()
  body = re.search(r"^function build_inputs \{.*?^\}\n", source, re.S | re.M).group(0)
  assert "build_sources || exit 1" in body
  assert "git rev-parse HEAD" not in body     # the commit alone no longer forces a pass
  assert 'echo "build-v2"' in body            # stamps written by the old inputs never match
