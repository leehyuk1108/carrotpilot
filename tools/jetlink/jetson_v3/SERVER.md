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
- `/models.json`에는 허용한 모델의 이름, SHA-256, 크기, 내비 지원 여부만 제공한다.
- `/models/<sha>.onnx.status`는 준비 요청과 진행률 조회를 겸한다. 콤마가 `ready`를 확인한 다음 `/models/<sha>.onnx`를 내려받는다. 파일은 요청한 순서대로 한 번에 1개씩 받고, 서버와 콤마에서 각각 검증한다.
- 재시작하면 캐시의 파일은 그대로 두고 요청이 올 때 다시 검증한다. `/health`의 verified는 이번 실행에서 확인한 수량이다.
- 서버컴이 오프라인이거나 모델을 받지 못하면 콤마가 원래 배포 경로로 시도한다. USB 기기에는 사용할 엔진이 있으면 그 엔진을 우선 사용한다.

## 새 버전을 배포할 때

`build.py`는 세 인수로 원본 폴더, 결과 폴더, Tailscale Serve HTTPS 기본 주소를 받는다. 원본 폴더에는 검증된 install-n16.sh, 서버 tar.gz와 대응하는 .sha256 파일만 필요하다. 모델이나 페어링 파일은 압축에 포함하지 않는다.

호스트 폴더에는 다음 파일을 둔다.

- 이 디렉터리의 mirror.py와 build.py가 생성한 ZIP, README.md, SHA256SUMS
- openpilot/common/jetson_models.json과 openpilot/selfdrive/modeld/jetlink/orin_download.py
- third_party/jetlink의 LICENSE 및 jetlink/registry/catalog.py와 lfs.py를 하위 jetlink/registry 경로에 배치한다. Windows에서 모듈을 단독으로 가져오므로 기존 저장소의 패키지 초기화 파일은 필요 없다.

작업 명령은 `python.exe -B -E -s "호스트 폴더\mirror.py"`다. 서버 프로그램을 변경한 경우에만 이 예약 작업을 중지하고 다시 시작한다. 설치 ZIP만 변경하면 프로세스를 재시작할 필요가 없다. 배포 후 PC에서 실제 주소의 ZIP을 내려받아 SHA-256을 대조한다. 콤마의 DNS 설정을 변경하지 않는다.

## 문제 발생 시

모델 준비가 실패하면 2분 뒤 재요청할 수 있다. 캐시 정리가 필요하면 다운로드 중인 요청이 없는지 먼저 확인하고, 서비스 중지 후 보관할 모델을 다른 폴더에 옮긴다. 서비스 중지는 이 예약 작업만 대상으로 한다. Tailscale 경로를 해제할 때도 포트 18771만 대상으로 하고 다른 서비스 설정은 유지한다.
