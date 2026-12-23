"""TCP to a V3 server on a Jetson that is a USB device of the comma. See tools/jetlink/host_link.py.

No gadget, UDC or USB role is touched in this mode, so a display on the same hub keeps its connection.
"""
import socket
import subprocess
import sys

from openpilot.selfdrive.modeld.jetlink import VENDOR
from openpilot.selfdrive.modeld.jetlink.orin import usb_hello
from jetlink.transport.base import LinkError, LinkTimeout
from jetlink.transport.tcp import DEFAULT_PORT, TcpTransport

sys.path.insert(0, str(VENDOR.parents[1] / 'tools/jetlink'))
import host_link


SEND_TIMEOUT = 5.


class HostTransport(TcpTransport):
  def __init__(self, sock, link):
    super().__init__(sock)
    self.link = link

  def send(self, msg_type, seq, parts=(), flags=0, timeout=None):
    # USB bulk fails at once when the Jetson loses power. TCP would keep a full buffer waiting for many minutes.
    super().send(msg_type, seq, parts, flags, SEND_TIMEOUT if timeout is None else timeout)

  def send_json(self, msg_type, seq, obj, flags=0):
    # The same V3 capability markers as on the gadget. The server reads them on any transport.
    super().send_json(msg_type, seq, usb_hello(self.protocol_version, msg_type, obj), flags)

  def link_info(self):
    return {'kind': 'cable', 'transport': 'tcp', 'mode': host_link.MODE, 'interface': self.link.interface,
            'local': host_link.COMMA, 'peer': host_link.JETSON, 'usb_speed': self.link.speed}


class HostLink:
  """One attachment of the Jetson, found again for every session. It holds nothing that needs closing."""
  def __init__(self):
    self.link = host_link.find()
    if self.link is None:
      raise LinkTimeout('No Jetson USB network device yet')

  @property
  def speed(self):
    return self.link.speed

  def present(self):
    return host_link.present(self.link)

  def connect(self, timeout=2.):
    try:
      link = host_link.prepare()
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
      raise LinkTimeout(f'Jetson USB network is not ready: {exc}') from exc
    if link[:2] != self.link[:2] or not self.present():
      raise LinkTimeout('Jetson USB network is still starting')
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
      sock.settimeout(timeout)
      # The fixed source address keeps this off Wi-Fi and LTE even if the interface vanishes right now.
      sock.bind((host_link.COMMA, 0))
      sock.connect((host_link.JETSON, DEFAULT_PORT))
      if not self.present():
        raise OSError('the interface changed')
      return HostTransport(sock, link)
    except OSError as exc:
      sock.close()
      # Linux on the Jetson brings the network up some seconds before the model server listens.
      raise LinkTimeout(f'Jetson model server is not answering yet: {exc}') from exc
    except BaseException:
      sock.close()
      raise

  def close(self):
    pass


__all__ = ['HostLink', 'HostTransport', 'LinkError', 'host_link']
