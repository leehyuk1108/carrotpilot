"""Download the Jetson image ahead of time. Runs only after the owner asked for it on the web page, and until it is complete."""
from tools.jetlink.image_download import daemon  # noqa: TID251 - top-level JetLink tools
def main():
  daemon()


if __name__ == '__main__':
  main()
