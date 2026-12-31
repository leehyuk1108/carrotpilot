"""콤마와 Carrot Web에서 함께 쓰는 음성·알림음 선택 규칙."""
from __future__ import annotations

import os

BASE_SOUND_DIRS: tuple[str, ...] = ("sounds", "sounds_eng", "sounds_chs")

# 운전자 주의·충돌·긴급 경고에 쓰이는 세 음원은 음량과 반복 주기를 유지한다.
STOCK_WARNING_FILES = frozenset({"prompt_distracted.wav", "warning_soft.wav", "warning_immediate.wav"})

# 알림음 팩(SoundChimePack)으로 교체되는 효과음 파일 집합
CHIME_FILES: frozenset[str] = frozenset({
  "engage.wav",
  "disengage.wav",
  "engage_tizi.wav",
  "disengage_tizi.wav",
  "refuse.wav",
  "prompt.wav",
  "tici_engaged.wav",
  "tici_disengaged.wav",
  "reverse_gear.wav",
})

# 한국어 TTS 음성 팩(SoundTtsPack): 0은 기본 원본(sounds)
TTS_PACK_DIRS: dict[int, str] = {
  1: "sounds_tts_clova",
  2: "sounds_tts_gemini",
}

# 알림음 팩(SoundChimePack): 0은 기본 원본(언어별 폴더)
CHIME_PACK_DIRS: dict[int, str] = {
  1: "sounds_chime_v1",
  2: "sounds_chime_v2",
  3: "sounds_chime_tesla",
  4: "sounds_chime_cadillac",
  5: "sounds_chime_apple",
}

ALLOWED_SOUND_DIRS: frozenset[str] = frozenset(
  (*BASE_SOUND_DIRS, *TTS_PACK_DIRS.values(), *CHIME_PACK_DIRS.values())
)


def read_sound_pack_settings(params) -> tuple[int, int]:
  """Params에서 (SoundTtsPack, SoundChimePack) 정수 값을 안전하게 읽는다."""
  try:
    tts_pack = int(params.get_int("SoundTtsPack"))
  except Exception:
    tts_pack = 0
  try:
    chime_pack = int(params.get_int("SoundChimePack"))
  except Exception:
    chime_pack = 0
  return (
    tts_pack if tts_pack in TTS_PACK_DIRS else 0,
    chime_pack if chime_pack in CHIME_PACK_DIRS else 0,
  )


def resolve_sound_pack_directories(base_dir: str, tts_pack: int, chime_pack: int) -> tuple[str, str, str]:
  """기본 언어 폴더와 팩 설정으로 (base_dir, tts_dir, chime_dir)을 계산한다.

  - TTS 팩은 한국어(sounds)일 때만 적용한다.
  - 알림음 팩은 언어와 무관하게 적용한다.
  """
  tts_dir = TTS_PACK_DIRS[tts_pack] if (base_dir == "sounds" and tts_pack in TTS_PACK_DIRS) else base_dir
  chime_dir = CHIME_PACK_DIRS[chime_pack] if chime_pack in CHIME_PACK_DIRS else base_dir
  return base_dir, tts_dir, chime_dir


def resolve_sound_pack_override(
  assets_root: str,
  lang_dir_name: str,
  filename: str,
  tts_pack: int,
  chime_pack: int,
) -> str | None:
  """선택된 팩 폴더에 대상 파일이 있으면 절대 경로를, 없으면 None을 반환한다."""
  if filename in STOCK_WARNING_FILES:
    return None
  _, tts_dir, chime_dir = resolve_sound_pack_directories(lang_dir_name, tts_pack, chime_pack)
  target_dir = chime_dir if filename in CHIME_FILES else tts_dir
  if target_dir == lang_dir_name:
    return None
  candidate = os.path.join(assets_root, target_dir, filename)
  if os.path.exists(candidate):
    return candidate
  return None
