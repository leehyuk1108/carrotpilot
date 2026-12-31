# Carrot web remote access through hyuklee.cc, 2026-11-29

Goal: a comma on this branch can open its Carrot web from anywhere at a fixed address,
`https://<dongle_id>.hyuklee.cc` (also `https://hyuklee.cc/<dongle_id>`), without Tailscale or a phone hotspot and
without its owner touching Cloudflare. Friends' devices work the same way.

Status: implemented and tested on a Mac only (Python gate, watchdog, Worker with fakes). Not deployed: no Worker,
no device, no real tunnel yet. Off by default on every device.

## Why this shape

- workers.dev cannot front a Cloudflare Tunnel. Quick tunnels (trycloudflare) promise no uptime, change address on
  every start and cap concurrent requests.
- A Worker that relays every request would spend the free 100k requests/day in a few hundred page opens (one Carrot
  web open is ~250 requests plus realtime traffic).
- Tailscale Funnel needs each device inside the owner's tailnet.
- So: one Cloudflare Tunnel per device on the zone `hyuklee.cc`, created by a small provisioning Worker. Device
  traffic goes edge -> tunnel -> device and never runs the Worker. Free-plan limits: 1,000 tunnels per account,
  200 DNS records per zone (this zone is new), so the Worker stops at MAX_DEVICES=150; Universal SSL covers
  `*.hyuklee.cc` one label deep, so device names are `<dongle_id>.hyuklee.cc`.

## Parts

### Provisioning Worker (`openpilot/tools/carrot_remote/worker`)

- `POST /api/v1/register` with exactly `{dongle_id, secret}` (16 lowercase hex; 64 hex generated once on the
  device). Everything is decided inside one SQLite-backed Durable Object under `blockConcurrencyWhile`, so
  concurrent first registrations end with exactly one owner, and the daily/per-IP/total caps are exact.
- First registration: claim (store `sha256(secret)` and a random operation id), create tunnel
  `carrot-<id>-<op>` with `config_src: local`, create the proxied CNAME, mark ready. Later registrations need the
  same secret (constant-time compare) and only fetch the token. A retry after a crash finds only the tunnel with this
  operation's name and adopts it only if it is explicitly locally managed (`config_src: local`); any other tunnel is never adopted, and a DNS record
  that points anywhere else is a 409 conflict, never overwritten.
- `GET /<dongle_id>` 302s to the device only when ready. No listing, no public admin route.
- The API token (Tunnel Edit on the account, DNS Edit on the zone) is a Worker secret only.

### Device: remote listener and gate (carrot_server)

- `0.0.0.0:7000` stays as it was. `127.0.0.1:7001` is added to the same aiohttp app. `server/remote_gate.py`
  decides by the accepting socket; an unreadable socket counts as remote. Loopback is not "local" on 7001.
- Remote requests must carry the registered Host, and the registration must match the current DongleId (a copied
  `/data` stays closed). Raw paths with `..`, `//`, `\` or encoded forms are refused.
- Without a session: login page, `POST /remote/api/login`, `/health` and static assets with a fixed list of asset
  extensions (no `.html`, no source maps, no listings). Assets are cached for a year only when the `v` query equals
  the file's real fingerprint.
- Login: scrypt, one hash at a time with at most 8 waiting, 4 KiB body, exact Origin, 5 failures per client lock
  5 minutes, 20 overall lock 10 minutes. A new password ends every lock (2026-12-30). Cookie `__Host-carrot_remote` (Secure, HttpOnly, SameSite=Strict, Path=/,
  no Domain), 30 days, stored hashed with the auth generation they were issued under. Changing the password, "log
  out all" and turning remote off bump the generation, so sessions end for good (an old sessions file put back, or a
  login whose password check started before, gets nothing; a login reads generation and password together under the
  lock the change holds), and requests already running are cancelled within about
  a second, including files aiohttp sends after the handler returned (their prepare() is watched). Login bodies are
  read whole however they are split.
- With a session (owner's choice, 2026-12-26; before that a list of allowed routes, refused settings and trimmed
  answers): the page does what the local page does. Only `REMOTE_BLOCKED` is refused: Carrot Vision (`POST /stream`,
  `/ws/camera/*`; WebRTC media does not pass the tunnel) and the raw streams (`/ws/raw/*`, `/ws/raw_multiplex`,
  `/ws/viz_can`). A new route is therefore open remotely unless it is added there.
- The 3D view, the pretty mode and HLV mode are open since 2026-12-31 (owner's choice). They read `/ws/viz` alone. A remote
  page has a queue of its own there also without `?navi=1`, so a slow one never holds up the phone app, and it gets the big
  messages compressed all the time, since they go over the comma's LTE. A recorded Traverse minute
  played through the real gate and page took about 80 KB/s (300 MB an hour); over a 28 and a 15 KB/s link no more than
  11 KB waited. No more is on its way than there is room for, also before the page's first word. The page does not open
  the navigation map's stream: there is one, and it would be taken from the screen in the car. A page that cannot connect tries again at 2, 4, 8
  and then every 15 s, and does not turn to the raw streams.
- Every device is a subdomain of one site, so a SameSite=Strict cookie also goes along with requests from another device's
  page. All requests but GET/HEAD and all WebSockets therefore need the exact Origin, and a GET whose `Sec-Fetch-Site` is
  same-site or cross-site is refused unless it is a navigation.
- Features that check the address themselves (`remote_support.validate_request`, `wayon_key.validate_request`,
  `navigation.same_origin`) take a request that carries `carrot_remote_session`, which only the gate sets, after the login.
  Behind the tunnel the peer is 127.0.0.1 and the scheme http, so their own checks could not pass.
- Every refused remote request, including the early ones (no session, remote off or wrong Host, bad path), logs one line
  (status, reason, method, route pattern; at most once a minute per kind). Every private answer is `no-store, private`, set
  when headers go out, so streams are covered too.
- Management (password, on/off, log out all) works from the device's own network or with a session. Locally: private peer
  address, a Host that is an IP, a single label, `localhost` or `*.ts.net` (so a DNS-rebinding page fails), JSON, and an
  Origin equal to that Host. A disable while an enable is still running wins: the final "turn on" and "turn off" take the
  same lock.
- State lives in `/data/carrot/remote/` (0700, files 0600), not in Params, so it never reaches params backups, QR
  backups, history or the settings snapshot.

### Device: connector (`scripts/carrot_remote_watchdog.sh`)

- Started by `launch_chffrplus.sh` next to the Carrot web watchdog, outside manager (a fork of the live manager
  mid-drive hangs on this kernel, `docs/rc2_midrive_swap_20261129.md`). It runs cloudflared only while `enabled`,
  the token, `config.yml` and the binary are present and the binary's sha256 matches the recorded pin; restarts with
  backoff; restarts on a new token; stops it when remote is turned off. The token goes in `TUNNEL_TOKEN`, not argv.
  The connector writes into a pipe that appends line by line to a size-capped log, so rotation really bounds it.
- `config.yml` (written by Carrot web) is the tunnel's only ingress: `<host> -> http://127.0.0.1:7001`, then 404.
  The tunnel is locally managed, so the Cloudflare account cannot point it at 7000 through the API.
- cloudflared 2026.11.0 linux-arm64 is pinned by URL and sha256 and stored as `/data/carrot/remote/cloudflared`,
  separate from the support tunnel's unpinned copy.

### Announcement notifications (same Worker)

- Phones subscribe at `https://hyuklee.cc/notify` (a small installable page with a service worker; iPhone needs Add to
  Home Screen, iOS 16.4+). Carrot web links there from the remote access panel. Only operator announcements are
  pushed; update notices never are.
- `Announcements` Durable Object: subscriptions (endpoint only, https on a known push service host; per-IP and total
  caps), the last 20 announcements, and the send job. Pushes carry no payload; the service worker fetches
  `/api/v1/announcements/latest` and shows it. One alarm run sends at most 40 pushes (free plan: 50 subrequests per
  invocation) and schedules the next; 404/410 removes the subscription. The VAPID key pair is generated by the
  Worker on first use and kept in DO storage.
- Operator page `/admin` and `/api/v1/admin/*`: a Cloudflare Access application (email one-time PIN) in front, and the
  Worker verifies the Access JWT itself (RS256 against the team's certs, AUD, issuer, expiry, ADMIN_EMAIL). Without
  the three vars admin is closed. Posting needs the site's own Origin and a second press.

## Trust (also in the user guide)

- hyuklee.cc operator / Cloudflare account: terminates TLS for every device, can read traffic including passwords,
  replace pages, impersonate or stop the service. A dashboard "migrate to remote-managed" on a device's tunnel would
  let the account choose its ingress again; that, and anything the operator deploys, is inside this trust.
- Registration is first come, first served. A dongle id is not secret; someone who registers it first blocks the
  owner and could put up a fake login page. Device identity proof is a follow-up.
- `tunnel_token` lets its holder run a connector for that hostname (impersonation). `device_secret` lets its holder
  fetch the token again. Both are only on the device, readable by its own user and root.
- Remote login holders operate the device: every setting (control and driver monitoring too, also while driving), terminals
  (a shell on the comma), updates, reboot, SSH keys, backups, raw logs, stored keys, the phone that opens the doors and the
  remote password (owner's choice, 2026-12-26). The remote password is all that stands between the internet and these.

## Not done

- No device, Cloudflare or browser-on-phone test yet; the fork hang and LTE behaviour only show on the device.
- No operator reset tool for a registry record (see the Worker README).
- Device identity proof at registration; per-uid firewall so the connector can reach nothing but 7001.
- Resource budgets measured on a device.
