# 젯슨 설치 파일과 모델 배포 서버

Windows 서버컴의 일반 사용자 예약 작업 `HLPilot-Jetson-Mirror`가 부팅 시 시작한다. 작업 폴더는 `$HOME\HLPilot-Jetson\host`이고 모델 보관 폴더는 그 옆의 `cache`다. 실행에 필요한 것은 Python 3.13과 Tailscale이다. WSL과 Docker는 쓰지 않는다.

## 확인

서버컴의 PowerShell에서 실행한다.

    Get-ScheduledTask -TaskName HLPilot-Jetson-Mirror
    Invoke-RestMethod http://127.0.0.1:18771/health
    tailscale serve status
    Get-ChildItem "$HOME\HLPilot-Jetson\cache" -File | Measure-Object -Property Length -Sum

Python은 루프백의 18771만 사용한다. Tailscale Serve가 같은 번호의 비공개 HTTPS 포트를 이 주소에 연결한다. 기존 Serve 경로는 유지한다. 이 포트에 Funnel과 공유기 포트 포워딩은 사용하지 않는다. 이 서비스에 접근할 수 있는 범위는 해당 tailnet의 접속 정책을 따른다.

- `/`에서 설치 꾸러미와 안내를 받는다. `/SHA256SUMS`는 ZIP 검증용이다.
- `/models`에는 모델별 진행률, 검증 결과와 준비된 ONNX의 다운로드 링크가 있다. 파일 검증과 젯슨의 엔진 생성 결과는 구분한다.
- `/models.json`에는 허용한 모델의 이름, SHA-256, 크기, 내비 지원 여부만 제공한다. `/inventory.json`은 진행 상태도 제공한다. 두 목록은 조회만으로 다운로드를 시작하지 않는다.
- `/models/<sha>.onnx.status`는 준비 요청과 진행률 조회를 겸한다. 콤마가 `ready`를 확인한 다음 `/models/<sha>.onnx`를 내려받는다. 파일은 요청한 순서대로 한 번에 1개씩 받고, 서버와 콤마에서 각각 검증한다.
- 재시작하면 캐시의 파일은 그대로 두고 요청이 올 때 다시 검증한다. `/health`의 verified는 이번 실행에서 확인한 수량이다.
- 서버컴이 오프라인이면 콤마는 commaai가 직접 공개한 저장소에서만 다시 시도한다. 거기에 없는 모델(`jetson_models.json`에서 `server`가 `true`인 4종)은 서버컴이 켜질 때까지 받지 못한다. 다른 개인의 서버는 쓰지 않는다. USB 기기에는 사용할 엔진이 있으면 그 엔진을 우선 사용한다.

## 전체 모델 미리 받기

이 서버는 `host\preload-all` 파일을 두고 실행한다. 시작할 때 이미 저장한 파일의 SHA-256부터 확인한 뒤 빠진 모델을 한 번에 하나씩 받는다. 초기 43종 전체는 40,986,245,778바이트다. 실행 중에는 원본 다운로드를 약 16 MiB/s로 제한하고 콤마의 개별 요청을 다음 일괄 다운로드보다 우선 처리한다. 전송 도중 재시작하면 해당 파일은 처음부터 받는다.

`server`가 `true`인 모델은 프로그램이 스스로 받지 않는다. 파일을 구해 아래 방법으로 직접 넣는다. 실패한 항목은 다른 모델 처리를 막지 않는다. 한 바퀴가 끝난 뒤 한 시간마다 누락분을 확인한다. 다운로드에 실패하면 원본으로부터 받은 안내 페이지나 잘못된 모델 파일은 배포하지 않는다. 같은 파일명으로 재배포된 Export 1855f69b와 1cfd2c45는 처음 등록한 공개 버전으로 고정했다.

별도로 원본을 구한 경우에는 전체 SHA-256과 바이트 수를 `/models.json`과 대조한다. 모두 일치할 때만 `cache\<sha>.onnx`로 넣는다. 기존 파일을 덮어쓰지 않는다. 다음 순회 또는 개별 요청 시 서버가 다시 검증한다. 모델 이름이 비슷해도 해시가 다르면 대체하지 않는다.

요청 시에만 받으려면 `preload-all` 파일을 다른 폴더로 옮긴 뒤 이 서비스만 재시작한다. 이미 받은 모델은 유지된다.

## 새 버전을 배포할 때

`build.py`는 세 인수로 원본 폴더, 결과 폴더, Tailscale Serve HTTPS 기본 주소를 받는다. 원본 폴더에는 검증된 install-n16.sh, 서버 tar.gz와 대응하는 .sha256 파일만 필요하다. 모델이나 페어링 파일은 압축에 포함하지 않는다.

호스트 폴더에는 다음 파일을 둔다.

- 이 디렉터리의 mirror.py와 build.py가 생성한 ZIP, README.md, SHA256SUMS
- 전체 모델을 미리 받는 경우 `preload-all`이라는 빈 파일
- openpilot/common/jetson_models.json과 openpilot/selfdrive/modeld/jetlink/orin_download.py
- third_party/jetlink의 LICENSE 및 jetlink/registry/catalog.py와 lfs.py를 하위 jetlink/registry 경로에 배치한다. Windows에서 모듈을 단독으로 가져오므로 기존 저장소의 패키지 초기화 파일은 필요 없다.

작업 명령은 `python.exe -B -E -s "호스트 폴더\mirror.py"`다. 서버 프로그램을 변경한 경우에만 이 예약 작업을 중지하고 다시 시작한다. 설치 ZIP만 변경하면 프로세스를 재시작할 필요가 없다. 배포 후 PC에서 실제 주소의 ZIP을 내려받아 SHA-256을 대조한다. 콤마의 DNS 설정을 변경하지 않는다.

## 문제 발생 시

모델 준비가 실패하면 2분 뒤 재요청할 수 있다. 캐시 정리가 필요하면 다운로드 중인 요청이 없는지 먼저 확인하고, 서비스 중지 후 보관할 모델을 다른 폴더에 옮긴다. 서비스 중지는 이 예약 작업만 대상으로 한다. Tailscale 경로를 해제할 때도 포트 18771만 대상으로 하고 다른 서비스 설정은 유지한다.
