# HLPilot · 새 NVMe에 JetLink V3 설치하기

대상은 Orin NX 8GB·16GB와 Orin Nano Super 8GB다. 이 꾸러미에는 젯슨용 ARM64 JetLink 서버 0.9, 설치 프로그램, USB SSH 관리 도구가 들어 있다. NVIDIA OS와 TensorRT는 보드에 맞춰 별도로 설치한다. Nano 4GB와 기존 Carrot 보호 이미지는 설치 대상에서 제외된다.

## 1. 콤마와 PC 준비

콤마에는 이 기능이 들어간 WIP-FR 빌드가 필요하다. /data/openpilot/tools/jetlink/v3_usb.py 파일이 있어야 한다. 콤마의 JetLink 전송 모드는 기본값 auto를 사용한다. 웹설정의 기존 젯슨 USB 관리 체크박스는 V2용이므로 바꿀 필요가 없다.

PC에서 Python 3.9 이상과 OpenSSH를 사용한다. 콤마에 SSH로 이미 로그인할 수 있어야 한다. 아래의 COMMA는 PC에 등록한 콤마 SSH 별칭 또는 comma@주소로 바꾼다. 처음 연결하는 콤마라면 먼저 소유자가 기기 호스트 지문을 확인해서 등록한다. Nano Super에서는 아래 명령의 nx를 모두 nano로 바꾼다.

압축을 풀고 폴더 안에서 실행한다.

    python3 jetson.py nx COMMA prepare

Windows에서는 python3 대신 py -3을 쓴다. request-nx.json에 콤마에서 만든 공개키가 담긴다. 개인키는 콤마에 남는다. 콤마마다 새 폴더를 쓰고 요청 파일과 설치 후 생성되는 영수증 파일을 공용 배포 폴더에 올리지 않는다.

## 2. 보드와 SSD 준비

기존 SSD와 다른 저장장치를 분리하고, 새 NVMe를 장착한다. 플래시 대상과 캐리어보드 모델을 확인한다. 펌웨어는 모듈에 기록되므로 기존 SSD를 다시 끼웠을 때 바로 부팅된다고 보장할 수 없다. 기존 설정과 복구 경로를 보관한다. 새 SSD에는 JetPack 7.2.1 / Jetson Linux R39.2.1을 설치한다.

- Orin NX는 캐리어보드 제조사의 R39.2.1 BSP와 QSPI 설치 절차를 따른다. NVIDIA P3768 기준 보드의 Super 프로필은 jetson-orin-nano-devkit-super이며 NX 8GB와 16GB에서도 쓴다. 다른 캐리어보드에 이 프로필을 임의 적용하지 않는다.
- NVIDIA Orin Nano Super 개발 키트는 JetPack 7.2.1 ISO를 USB 메모리에 기록해 부팅하고 설치 대상으로 새 NVMe를 선택한다. 먼저 UEFI/QSPI 준비 상태를 확인한다.
- Ubuntu 호스트에서 BSP를 쓰는 경우에만, apply_binaries.sh까지 마친 뒤 플래시 전에 다음 명령으로 설치 꾸러미를 rootfs에 미리 넣을 수 있다. 이 명령은 디스크에 플래시하지 않는다.

    sudo bash prepare-bsp.sh nx /path/to/Linux_for_Tegra

NVIDIA 보드 표와 설치 방법
https://docs.nvidia.com/jetson/archives/r39.2.1/DeveloperGuide/IN/QuickStart.html

Nano 개발 키트 안내
https://docs.nvidia.com/jetson/orin-nano-devkit/user-guide/quick_start.html

설치 이미지
https://developer.nvidia.com/embedded/jetpack/downloads

## 3. 젯슨에서 최초 한 번

젯슨 첫 부팅에서 관리자 계정을 만든다. 1번의 request-nx.json을 포함한 폴더를 USB 메모리 등으로 젯슨의 홈 디렉터리에 복사한다. BSP에 넣었다면 /opt/hl-jetson-kit을 연다. 아래 명령은 젯슨의 로컬 화면이나 USB 시리얼 로그인에서 실행한다.

    sudo /usr/bin/python3 -I install.py check
    sudo /usr/bin/python3 -I install.py usb

USB SSH 구성에 OpenSSH 서버, NetworkManager와 iproute2가 필요하다. 빠진 패키지가 있으면 최초 한 번 유선망 또는 Wi-Fi가 필요하다. 기존 SSH 서버 설정은 유지한다. 새로 설치하는 OpenSSH의 일반 SSH 자동 시작은 막고 콤마 USB 전용 리스너만 설정한다.

화면에 나온 젯슨 SSH 호스트 지문을 기록한다. 생성된 receipt-nx.json을 USB 메모리로 원래 PC의 꾸러미 폴더에 복사한다. 영수증에는 공개키, 지문, 로그인 이름만 있다.

## 4. 콤마와 젯슨 연결

시동을 끄고 콤마와 젯슨의 전원을 유지한다. 아직 젯슨 USB 케이블을 연결하지 않은 상태에서 PC에서 실행한다.

    python3 jetson.py nx COMMA hold

젯슨을 USB 호스트로, 콤마를 장치로 연결한다. 젯슨에는 별도 전원을 공급하고 USB 3 데이터 케이블을 사용한다. USB 주소가 잡히면 PC에서 실행한다.

    python3 jetson.py nx COMMA pair

3번 화면의 지문과 동일할 때만 YES를 입력한다. 실제 SSH 로그인을 검증한 뒤 콤마 인터넷 공유를 요청한다. 콤마에 인터넷 연결이 필요하다. 20~40초 뒤 다음을 실행한다.

    python3 jetson.py nx COMMA runtime

젯슨 로컬 관리자 암호로 sudo를 승인한다. TensorRT 패키지가 빠졌으면 R39.2.1에 맞는 NVIDIA 저장소가 구성되어 있어야 한다. 설치기는 libnvinfer10, libnvinfer-plugin10, libnvonnxparsers10을 확인한 뒤 포함된 서버 파일의 SHA-256을 확인하고 설치한다. 기존 모델과 TensorRT 엔진은 새 OS에서 다시 준비한다.

runtime이 성공하면 콤마가 추론 서버 검색을 재개한다. 설치 중에는 USB 연결을 유지하기 위해 새 서버 검색만 최대 60분 보류한다. 시동을 켜면 보류가 풀린다. 중단 시에는 아래 명령으로 즉시 재개할 수 있다.

    python3 jetson.py nx COMMA resume

젯슨에 처음부터 인터넷이 있다면 3번에서 usb 대신 install로 서버까지 설치할 수 있다. 이때는 4번에서 hold와 runtime을 생략하고 연결 후 pair만 한다.

## 5. 사용과 확인

웹설정 → 도구 → 주행 모델 → 외장 모델 · Jetson에서 연결 정보 및 설정을 펼치고 SSH 연결 확인을 누른다. N16 Nav를 먼저 예약한다. 인터넷이 연결된 콤마가 서버컴에서 모델을 받고, 크기와 SHA-256을 확인한 뒤 젯슨에 USB로 전송한다. 젯슨에 엔진이 이미 있으면 다운로드를 생략한다. 서버컴이 보이지 않으면 기존 모델 출처를 시도한다. 엔진 생성 중 전원을 유지한다. 웹설정에서 준비 완료와 실제 추론 모델을 따로 확인한다.

PC에서 콤마를 경유한다. 전송하는 파일명은 새 경로를 사용한다. 기존 파일을 덮어쓰지 않는다.

    python3 jetson.py nx COMMA status
    python3 jetson.py nx COMMA shell
    python3 jetson.py nx COMMA logs
    python3 jetson.py nx COMMA run df -h
    python3 jetson.py nx COMMA put local.txt /tmp/received.txt
    python3 jetson.py nx COMMA get /tmp/received.txt verified.txt
    python3 jetson.py nx COMMA internet-off
    python3 jetson.py nx COMMA internet-on

콤마 자체의 터미널에서도 접속할 수 있다.

    python3 /data/openpilot/tools/jetlink/v3_usb.py nx shell

USB 관리는 auto 모드의 CDC-NCM 네트워크를 사용한다. 젯슨의 TCP 2222는 해당 USB 인터페이스에서 콤마 주소 192.168.60.1만 받아들인다. SSH 암호 로그인과 루트 로그인은 허용하지 않는다. 네트워크 설정 전용 명령 하나만 암호 없이 sudo를 사용한다. 일반 관리자 작업은 젯슨 관리자 인증이 필요하다. USB 분리, 젯슨 절전, 콤마 재부팅 또는 모델 전환 중에는 세션이 끊길 수 있다. 다시 연결한 뒤 status를 확인한다.

USB SSH를 중지하려면 젯슨 로컬 터미널에서 sudo systemctl disable --now hl-jetson-usb.service를 실행한다. 다시 켤 때는 enable --now를 사용한다. 기존 V2 키, 펌웨어 및 콤마의 기존 모델 선택은 변경하지 않는다.

## 출처와 범위

https://github.com/ssikssik/ssikssik-jetson/blob/25132c858564ec0ea91409ad7f0582acbb7db1d4/install.md

서버는 0.10.4-ssikssik-0.9 ARM64 원본 릴리스다. 원본 라이선스는 번들 안과 LICENSE-JETLINK에 포함된다. NX와 Nano 실기기 검증 전이다. 모델 43종의 빌드 성공, 주행 성능, 장시간 안정성 및 절전 복귀는 보드별 확인이 필요하다. 이 꾸러미는 젯슨 추론·SSH·인터넷 공유용이며 기존 별도 HUD나 Navdy 호스트 서비스는 설치하지 않는다.
