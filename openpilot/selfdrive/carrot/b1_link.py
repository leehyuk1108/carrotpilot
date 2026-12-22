"""Carrot-B1 보드에 붙는 블루투스 간격을 커널에 미리 알린다. 관리자 권한이 있어야 해서 b1_can.py가 sudo로 따로 부른다.

그냥 두면 콤마는 67.5ms마다 한 번만 이야기하고 0.42초만 막혀도 끊는다. 그래서 쓰기 하나가 73~337ms로 들쭉날쭉했고 계기판
깜빡이가 버벅였다(2026-12-23 차에서 잼). 10~15ms로 붙으면 19~49ms다. 붙은 뒤에 바꾸는 요청은 보드의 같은 요청과 부딪혀
거절되므로 붙기 전에 알려야 한다. 블루투스가 다시 켜지면 잊으므로 붙을 때마다 부른다.
"""
import ctypes
import os
import select
import struct
import sys

LOAD_CONNECTION_PARAMETERS = 0x35
LOW, HIGH, LATENCY, TIMEOUT = 8, 12, 0, 400   # 1.25ms, 1.25ms, 번, 10ms 단위. 보드가 스스로 부탁하는 값과 같다


def packet(address):
  body = struct.pack('<H', 1) + bytes.fromhex(address.replace(':', ''))[::-1] + struct.pack('<BHHHH', 1, LOW, HIGH, LATENCY, TIMEOUT)
  return struct.pack('<HHH', LOAD_CONNECTION_PARAMETERS, 0, len(body)) + body   # 0 = hci0


def load(address):
  """커널의 답. 0이면 됐다."""
  libc = ctypes.CDLL(None, use_errno=True)
  fd = libc.socket(31, 3 | os.O_CLOEXEC, 1)   # AF_BLUETOOTH, SOCK_RAW, BTPROTO_HCI
  if fd < 0:
    raise OSError(ctypes.get_errno(), 'socket')
  try:
    if libc.bind(fd, struct.pack('<HHH', 31, 0xffff, 3), 6) < 0:   # 장치 하나가 아니라 관리 통로
      raise OSError(ctypes.get_errno(), 'bind')
    os.write(fd, packet(address))
    while select.select([fd], [], [], 2)[0]:
      d = os.read(fd, 512)
      if len(d) >= 9 and d[:2] in (b'\1\0', b'\2\0') and struct.unpack_from('<H', d, 6)[0] == LOAD_CONNECTION_PARAMETERS:
        return d[8]
    return 1
  finally:
    os.close(fd)


if __name__ == '__main__':
  sys.exit(load(sys.argv[1]))
