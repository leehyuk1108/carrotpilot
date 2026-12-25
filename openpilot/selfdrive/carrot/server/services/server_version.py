"""Which version this server runs, for pages that stay open over an update.

A page that was open before the comma was updated and restarted goes on running its old code. So every page is told the
version it came from (bootstrap.serverVersion), and every answer of the API says which one is running now. When they
differ, the page opens itself again (web/js/shared/app_version.js). It is the commit at the start of this process: an
update that was pulled but not started yet changes nothing.
"""
from pathlib import Path

from aiohttp import web

from tools.jetlink import job_log  # noqa: TID251 - top-level JetLink tools

HEADER = "X-HL-Version"
RUNNING = (job_log.commit(Path(__file__).resolve().parents[5]) or "")[:12]


async def add_version(request: web.Request, response: web.StreamResponse) -> None:
  # Through remote access only with a session: the version is nothing for strangers.
  if RUNNING and request.path.startswith("/api/") and (not request.get("carrot_remote") or request.get("carrot_remote_session")):
    response.headers[HEADER] = RUNNING


def register(app: web.Application) -> None:
  app.on_response_prepare.append(add_version)
