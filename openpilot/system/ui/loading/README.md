# 콤마 4 로딩 화면 추가하기

기존 HLPilot이 기본 화면입니다. 새 디자인은 이 폴더의 `themes/` 아래에 추가하세요. 당근웹과 부팅 화면이 같은 폴더를 읽습니다. 폴더 안에서 프로그램을 실행하지 않습니다.

## AI에 복사해서 보낼 요청 예시

> 첨부한 그림으로 콤마 4 로딩 화면을 하나 추가해 줘. 먼저 openpilot/system/ui/loading/README.md를 읽어 줘. 표시 이름은 ‘새벽’, 폴더는 dawn, 효과는 fade로 해 줘. 새 폴더 안에 theme.json과 boot.png만 추가하고, 기존 디자인이나 기본값은 유지해 줘. 상하 잘림과 진행률 위치를 확인하고 자동 등록 테스트를 실행한 뒤 미리보기를 보여 줘.

## 그림 한 장으로 만들기

1. `themes/dawn/`처럼 새 폴더를 만듭니다. 폴더 이름은 저장된 설정에서 사용하는 ID입니다. 첫 글자는 영문 소문자, 나머지는 영문 소문자·숫자·하이픈·밑줄을 써서 총 32자 이내로 만드세요. `stock`은 기본 화면, `white`는 기존 HLPilot K8 선택을 유지하기 위한 ID입니다.
2. 아래 두 항목을 `theme.json`에 UTF-8로 저장합니다. 이름은 40자 이내입니다. 나중에 표시 이름만 바꿀 때는 폴더 이름을 그대로 둡니다.

```json
{
  "name": "새벽",
  "style": "fade"
}
```

3. 같은 폴더에 `boot.png`를 넣습니다. 파일 크기는 512 KiB 이하, 해상도는 **536 × 268**, 형식은 8비트 RGB 또는 RGBA, 인터레이스는 꺼 주세요. 검은 배경을 권장합니다. 실제 화면과 미리보기는 위아래 14픽셀씩 잘라 가운데 536 × 240을 보여 줍니다. 화면 상단 23픽셀 부근과 아래쪽 188~220픽셀은 주소나 진행률에 쓰이니 비워 두세요.
4. 당근웹에서 **화면 표시 → 화면 모양·밝기 → 로딩 화면**을 다시 엽니다. 새 이름을 선택하고 미리 본 뒤 정차 중 저장하면 다음 부팅부터 적용됩니다. 저장은 기기별로 유지됩니다. 손상되거나 빠진 디자인은 선택 목록에서 제외되며, 저장한 디자인이 없으면 기본 화면이 나옵니다.

## K8처럼 좌우로 빛을 펼치기

`themes/white/`를 **새 폴더에 복사**합니다. 이름만 바꾸고 `style`은 `lights`로 둡니다. `boot.png`는 첫 정지 화면이며, 웰컴라이트는 `light.png` 한 장의 조각을 좌우로 대칭 복사해 그립니다. 원본처럼 투명한 268 × 420 RGBA PNG를 쓰세요. 크기와 인코딩 제한은 위와 같습니다.

| 조각 | 시작점 x, y | 너비 × 높이 | 용도 |
| --- | --- | --- | --- |
| 배경 | 0, 0 | 268 × 240 | 오른쪽 절반 |
| 가로 LED | 0, 240 | 196 × 96 | 중앙에서 바깥쪽으로 켜짐 |
| 세로 LED | 196, 240 | 72 × 128 | 끝에서 아래로 켜짐 |
| 로고 | 0, 369 | 212 × 50 | 중앙에 한 번 표시 |

## 확인 방법

저장소 최상위 폴더에서 목록을 출력해 새 ID와 표시 이름을 확인하세요. 웹 미리보기의 진행률은 예시입니다. 실제 부팅 화면은 빌드에서 전달한 값만 표시하며, 주행 화면과 경고가 우선합니다.

```sh
python3 -c "from openpilot.system.ui.loading.options import themes; print([(t.id, t.name) for t in themes()])"
python3 -m pytest -q openpilot/system/tests/test_loading_themes.py openpilot/system/tests/test_loading_session.py openpilot/selfdrive/carrot/server/tests/test_loading_screen.py openpilot/common/tests/test_spinner.py
```

기존 효과를 재사용하면 공통 코드를 고칠 필요가 없습니다. 완전히 새로운 효과를 만들 때만 `options.py`의 허용 형식과 이미지 검사, `art.py`의 기기 렌더링, `openpilot/selfdrive/carrot/web/js/pages/loading_screen.js`의 미리보기를 함께 맞추세요. 부팅 창 전환은 `session.py`, 설정 저장은 `openpilot/selfdrive/carrot/server/features/loading_screen.py`가 담당합니다.
