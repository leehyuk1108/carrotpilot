"""The history of updates: git's own record for the comma, one line per confirmed update for the Jetson."""
import asyncio
import json
import subprocess

import pytest

from openpilot.selfdrive.carrot.server.services import git_state, git_status, update_history
from openpilot.selfdrive.carrot.server.services.update_notes import NOTES_PATH

DAY = 86400
START = 1798000000


@pytest.fixture
def repo(tmp_path, monkeypatch):
  origin, device = tmp_path / 'origin', tmp_path / 'device'

  def git(where, *args, at=START):
    env = {'GIT_COMMITTER_DATE': f'{at} +0900', 'GIT_AUTHOR_DATE': f'{at} +0900', 'PATH': '/usr/bin:/bin:/opt/homebrew/bin', 'HOME': str(tmp_path),
           'GIT_CONFIG_NOSYSTEM': '1'}
    return subprocess.run(['git', '-c', 'user.name=x', '-c', 'user.email=x@example.com', '-C', str(where), *args], check=True, capture_output=True,
                          text=True, env=env).stdout.strip()

  def commit(name, subject, text='x', at=START):
    path = origin / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    git(origin, 'add', '-A', at=at)
    git(origin, 'commit', '-qm', subject, at=at)
    return git(origin, 'rev-parse', 'HEAD')

  origin.mkdir()
  git(origin, 'init', '-qb', 'WIP')
  commit('a', 'First')
  git(tmp_path, 'clone', '-q', str(origin), str(device))
  monkeypatch.setattr(git_status, 'REPO_DIR', str(device))
  update_history._told.clear()
  return origin, device, git, commit


def pull(device, git, at):
  git(device, 'fetch', '-q', at=at)
  git(device, 'reset', '--hard', at=at)  # as every update does before it
  git(device, 'merge', '-q', '--ff-only', 'origin/WIP', at=at + 1)


def told(device, updates, paths=()):
  return asyncio.run(update_history.describe(updates, paths, str(device)))


def test_every_update_is_listed_with_its_time_and_the_words_for_drivers(repo):
  origin, device, git, commit = repo
  steer = commit('steer.py', 'Steer better')
  screen = commit('openpilot/selfdrive/carrot/cluster/x.py', 'Draw better')
  commit(NOTES_PATH, 'Notes', json.dumps({'version': 1, 'notes': [{'commits': [steer[:8]], 'ko': '조향이 좋아졌어요', 'en': ''},
                                                                 {'commits': [screen[:8]], 'ko': '화면이 좋아졌어요', 'en': ''}]}))
  pull(device, git, START + DAY)
  last = commit('b', 'Nobody told about this')
  pull(device, git, START + 2 * DAY)

  updates = update_history.comma_updates(str(device))
  assert [u['time'] for u in updates] == [START + 2 * DAY + 1, START + DAY + 1, START]
  assert updates[0]['to'] == last and updates[-1]['from'] is None  # the clone
  newest, before, first = told(device, updates)
  assert newest['notes']['items'] == [] and [c['subject'] for c in newest['notes']['undescribed']] == ['Nobody told about this']
  assert [item['ko'] for item in before['notes']['items']] == ['화면이 좋아졌어요', '조향이 좋아졌어요'] and before['notes']['undescribed_count'] == 0
  assert first['notes'] is None and first['from'] is None and newest['to'] == last[:8]

  # The Jetson's list says nothing about the steering of the comma.
  steps = [{'time': 1, 'from': old, 'to': last[:12], 'branch': None} for old in (steer[:12], before['from'])]
  only = told(device, steps, update_history.JETSON_PATHS)
  assert [[item['ko'] for item in row['notes']['items']] for row in only] == [['화면이 좋아졌어요']] * 2


def test_going_back_and_changing_the_branch_are_told_apart(repo):
  origin, device, git, commit = repo
  first = git(device, 'rev-parse', 'HEAD')
  commit('b', 'More')
  pull(device, git, START + DAY)
  git(device, 'reset', '--hard', first, at=START + 2 * DAY)
  git(device, 'checkout', '-qb', 'other', 'origin/WIP', at=START + 3 * DAY)
  git(device, 'reset', '--hard', at=START + 3 * DAY + 5)
  branch, back, *_ = told(device, update_history.comma_updates(str(device)))
  assert branch['branch'] == 'other' and back['branch'] is None and back['notes']['commits'] == 0


def test_steps_of_one_change_are_one_update_and_a_change_that_was_undone_is_none(repo):
  origin, device, git, commit = repo
  first = git(device, 'rev-parse', 'HEAD')
  middle = commit('b', 'More')
  pull(device, git, START + DAY)
  last = commit('c', 'Even more')
  pull(device, git, START + DAY + 20)
  updates = update_history.comma_updates(str(device))
  assert [(u['from'], u['to']) for u in updates] == [(first, last), (None, first)] and middle != last
  git(device, 'reset', '--hard', first, at=START + 2 * DAY)
  git(device, 'reset', '--hard', last, at=START + 2 * DAY + 3)
  assert update_history.comma_updates(str(device)) == updates


def test_the_answers_are_kept_until_the_notes_change(repo, monkeypatch):
  origin, device, git, commit = repo
  commit('b', 'More')
  pull(device, git, START + DAY)
  asked, real = [], update_history._git

  async def counted(args, **kw):
    asked.append(args)
    return await real(args, **kw)

  monkeypatch.setattr(update_history, '_git', counted)
  updates = update_history.comma_updates(str(device))
  assert told(device, updates) == told(device, updates) and len(asked) == 1
  (device / NOTES_PATH).parent.mkdir(parents=True)
  (device / NOTES_PATH).write_text(json.dumps({'version': 1, 'notes': [{'commits': [updates[0]['to'][:8]], 'ko': '나중에 쓴 설명', 'en': ''}]}))
  assert told(device, updates)[0]['notes']['items'][0]['ko'] == '나중에 쓴 설명'


def test_without_a_record_the_page_still_works(tmp_path, monkeypatch):
  assert update_history.comma_updates(str(tmp_path)) == [] and update_history.last_comma_update(str(tmp_path)) is None
  assert asyncio.run(update_history.describe([], (), str(tmp_path))) == []
  folder = tmp_path / '.git/logs'
  folder.mkdir(parents=True)
  (folder / 'HEAD').write_bytes(b'\xff broken\n' + b'0' * 40 + b' ' + b'a' * 40 + b' A > B <x@example.com> 1798000000 +0900\tclone: from x\n')
  assert update_history.comma_updates(str(tmp_path)) == [{'time': 1798000000, 'from': None, 'to': 'a' * 40, 'branch': None}]


def test_the_time_of_the_last_update_is_the_real_one(tmp_path, monkeypatch):
  monkeypatch.setattr(git_state, 'read_git_state', lambda: {'git_pull_time': 1})
  monkeypatch.setattr(update_history, 'last_comma_update', lambda: 5)
  assert git_state.read_custom_meta_value('GitPullTime') == '5' and git_state.read_custom_meta_value('Other') is None
  monkeypatch.setattr(update_history, 'last_comma_update', lambda: None)
  assert git_state.read_custom_meta_value('GitPullTime') == '1'


def test_jetson_updates_of_one_board(tmp_path):
  path = tmp_path / 'history.json'
  assert update_history.jetson_updates(None, path) == []
  rows = [{'time': 1, 'board': 'nx', 'from': None, 'to': 'a' * 12}, {'time': 2, 'board': 'nano', 'from': 'a' * 12, 'to': 'b' * 12},
          {'time': 3, 'board': 'nx', 'from': 'a' * 12, 'to': 'c' * 12}]
  path.write_text(json.dumps(rows))
  assert [u['time'] for u in update_history.jetson_updates('nx', path)] == [3, 1]
  assert [u['time'] for u in update_history.jetson_updates(None, path)] == [3, 2, 1]
  path.write_text(json.dumps([*rows, {'time': 4, 'board': 'nx', 'from': '--output=/x', 'to': 'c' * 12}]))
  assert [u['time'] for u in update_history.jetson_updates('nx', path)] == [3, 1]  # Nothing that is no version reaches git.


def test_a_git_that_fails_is_asked_again(repo, monkeypatch):
  origin, device, git, commit = repo
  commit('b', 'More')
  pull(device, git, START + DAY)
  updates, real = update_history.comma_updates(str(device)), update_history._git

  async def broken(args, **kw):
    return 124, 'timed out'
  monkeypatch.setattr(update_history, '_git', broken)
  assert told(device, updates)[0]['notes'] is None
  monkeypatch.setattr(update_history, '_git', real)
  assert told(device, updates)[0]['notes']['commits'] == 1


def test_a_huge_update_says_that_there_is_more(repo, monkeypatch):
  origin, device, git, commit = repo
  for n in range(4):
    commit(f'f{n}', f'Change {n}')
  pull(device, git, START + DAY)
  updates = update_history.comma_updates(str(device))
  for most, truncated in ((3, True), (4, False)):
    monkeypatch.setattr(update_history, 'MOST', most)
    update_history._told.clear()
    notes = told(device, updates)[0]['notes']
    assert notes['truncated'] is truncated and notes['commits'] == notes['undescribed_count'] == min(most, 4)
