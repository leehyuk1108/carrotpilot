"""Low priority USB cluster publisher. Graphics stay on the Jetson."""
def main():
  from tools.jetlink.jetson_v3.cluster_link import publish  # noqa: TID251
  publish()
