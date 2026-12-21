"""Optional paired LAN maintenance; never part of modeld's realtime path."""
from pathlib import Path
from threading import Thread

from tools.jetlink.manage_jetson import daemon  # noqa: TID251 - top level device tools


def main():
  if Path('/data/hl-jetson/v3/nx/welcome.enabled').is_file():
    from tools.jetlink.jetson_v3.acc_sender import observe  # noqa: TID251 - top level device tools
    Thread(target=observe, name='nx-acc', daemon=True).start()
  daemon()


if __name__ == '__main__':
  main()
