# KovaLink Gateway

On comma, manager installs the bundled Gateway Python packages at boot in a
separate, low-priority process, including when the vehicle is already onroad.
The installation uses the checked-in AGNOS wheels and validates them against
`uv.lock` without network access. Later boots reuse the installed packages.
The Gateway starts automatically when its packages are ready.

For a first install, use the `master-jh` branch in the standard kovapilot
installation flow. A fresh checkout of that branch carries the wheels and
starts Gateway on the first normal AGNOS boot.

The native loopback endpoint is `http://127.0.0.1:8082`. Wi-Fi access uses
TLS on the current private IPv4 address of `wlan0`, for clients on that subnet.
The listener follows Wi-Fi address changes and closes old WebSockets. When
AGNOS restricts interface binding to privileged users, the regular Gateway
process binds the exact Wi-Fi address and enforces the same peer and
authentication checks on each request.

## Automatic Wi-Fi connection

Boot comma and open KovaLink on the same private Wi-Fi network. The device
creates its TLS identity automatically and announces `_kovalink._tcp` after
the listener binds. Link checks the Gateway's local network access mode and
pins the certificate for the connection. If discovery is unavailable, use
**IP로 연결** from the phone.

Devices on the same private subnet can use the Gateway's allowlisted
telemetry, camera and settings APIs. Automatic Wi-Fi connections can save
catalog settings marked writable, including control preferences. Each
setting follows its save and apply policies. Git maintenance uses the
authorized in-place change below.
Use a network whose members you trust.

### Owner phone

Git apply, device restart and Tailscale need the owner phone. On automatic
Wi-Fi, register it from KovaLink offroad or while fully stopped in Park or Drive with the brake held and assistance disengaged: **장치 연결 → 소유자로
등록** asks the comma for a code (`POST /v1/owner/pair`). The comma shows a
six-digit code locally (offroad alert or ignition-on display) for up to two minutes. Starting to move, enabling assistance or losing the required vehicle signals invalidates the challenge. Typing it in KovaLink
(`POST /v1/owner/confirm`) returns a new owner token once. The Gateway keeps
only its SHA-256 in `owner.sha256` next to the automatic TLS identity.

The owner phone sends `Authorization: Bearer <token>` on every request. Other
phones on the subnet keep the automatic access above without a header. A
request that sends a wrong or revoked owner token gets 401. Five wrong codes
end the code. Each new physical code registers one additional, equal owner;
an existing phone continues to work without pairing again. Updating from a
single-owner installation retains that credential as `legacy`. A confirmation
with the existing owner bearer rotates only that registration, preserving its
ID and label; without a bearer, a physical PIN creates a separate entry.
If a phone forgot its token, revoke its old ID separately.

On the comma, from the openpilot checkout as the Gateway OS user, run
`python3 -m openpilot.kovapilot.gateway.owner_registry list` **before and
after pairing one phone**. The one new ID is that phone, not a token. Use
`… owner_registry label ID "phone name"` immediately while the phone is
known, then later `… owner_registry revoke ID`. If more than one unknown ID
appears, do not guess: identify the phones before revoking. The old protocol
provides no hardware ID or phone name. Use `… owner_registry clear --all` to
remove all registrations; to replace the sole owner, clear and then pair the
new phone. No phone app change, HTTP management endpoint or restart is
needed. A damaged registry denies owner access and blocks enrollment rather
than silently dropping valid entries. After checking the cause, the local
`clear --all` is an explicit recovery. An older single-owner Gateway cannot
read the new multi-owner file; downgrading does not retain phone access.
The original automatic Wi-Fi guest access is not an owner right and
is unchanged. Revocation denies new authenticated requests; it cannot undo a
completed action or recall a camera session already handed to WebRTC.

`GET /v1/health` on Wi-Fi also reports `owner` (this request is from the
owner), `ownerRegistered` and `ownerPairing` (the code flow is available).
With the bearer setup below, the provisioned token is the owner token and
code pairing is unavailable.

Settings with `savePolicy: anytime` accept authorized saves independently of
ignition and gear. Brightness and stock ACC diagnostics are live. Cruise
accelerator sync takes its saved value when `card` starts. The settings
response reports the running process's acknowledged value separately, with
`applyState` set to `applied`, `pendingRestart`, or `awaitingStart`.
Saving never restarts the process.

`engagement.auto_cruise` (automatic cruise, formerly `engagement.auto_engage`) can be saved while driving.
`selfdrived` re-reads it about once a second: turning it off stops any later automatic start at once,
and turning it on arms the next departure from Park. The Gateway reports the
value `selfdrived` last published as `appliedValue`, `applyState: applying`
until it matches, and per-axis `runtimeStates`. It works with openpilot
longitudinal control and, on Hyundai/Kia CAN FD angle steering cars, with stock longitudinal (from the next start).

`cruise.curve_slowdown` defaults to `0` (off) and uses `1` for on. On a
supported vehicle, authorized users can save the preference while openpilot
longitudinal control is off. The Gateway reports `awaitingLongitudinal` until
that dependency is active and `awaitingStart` if the planner has yet to
acknowledge a value. When the planner's `appliedValue` differs from the saved
`value`, the Gateway reports `pendingParked`. The running planner applies the
change in Park at a standstill with controls disengaged. An unsupported vehicle
or planner reports `applyStatus: unsupported` and the setting is read-only.

The `cruise.openpilot_longitudinal` switch shows the existing
`AlphaLongitudinalEnabled` preference as 0 or 1 and reports the effective
`CarParams.openpilotLongitudinalControl` separately. It is writable when
the current vehicle supports alpha longitudinal and the device sees Park,
standstill and disengaged controls. Writes include `expectedValue` for the
last reviewed preference. The next normal vehicle session performs the
standard capability checks and applies the preference.

The `software.auto_update` switch (group `software`, janpoo6427 2026-12-01)
is the stock `DisableUpdates` param: 1 (on, the default when the param is
missing) = 0 in the param. A value already on the comma is kept. It is
written by the same clients as a branch or commit (native loopback or the
registered phone; otherwise `access: readOnly`, 403), at any vehicle state,
with or without `expectedValue`. Off:

- the Gateway removes `finalized/.overlay_consistent` and sets
  `UpdateAvailable`/`UpdaterFetchAvailable` false at once;
- `updated` no longer exits when it starts with the param set. It reads the
  param every second, stops a running Git/LFS command or the finalize copy
  (commands run as root finish), drops the downloaded version (the ready flag,
  then the finalized copy; never the running folder) and waits;
- the launch script does not swap in a downloaded version and removes its
  ready flag (`kova_auto_update`).

On again, `updated` wakes within a second and checks and downloads as before
(the overlay is made again after a stopped download). The setting item and
`GET /v1/git/status` report `stagedUpdate` (below).

## Settings shown, hidden or unsupported (kova_settingsfix_1204)

janpoo6427 2026-12-04 13:47: KovaLink does not judge conditions. It shows and
hides settings by the rules the comma sends. The comma judges every setting
in one place (`openpilot/kovapilot/config/setting_conditions.py`) from the
definition (`kova_params.json`), this start's `CarParams` and the saved
values. The car uses the same judgement: a setting hidden by its conditions
is off on the car. Hiding never changes a saved value (janpoo 11:45 A).

Definition (`kova_params.json`, the one place every setting is defined,
including `cruise.openpilot_longitudinal` and `software.auto_update`, which
keep their stock Params as `storage`):

- `statusTitle`: the title of the setting's `runtimeStates` row (the old
  gateway list `TITLES` is gone).
- `offValue`: the value that turns it off (row `off`; the value the car runs
  while a condition is not met); `"none"` = never off (display settings).
- `errorValue`: the value the car code uses when the saved settings cannot be
  read (the `defaultValue` when absent).
- `dependencies`: in order = the order of the guide text. A car or start
  condition is `{"condition": id}`; with `"setting"` it names the setting that
  changes it (openpilot longitudinal: the setting stays in its own place). A
  setting value is `{"setting": key, "equals": v}` or `{"setting": key,
  "in": [..]}`; the first one is the parent the setting is drawn under.
- `optionRequires`: conditions of single values, keyed by the value as text:
  `{"2": {"requires": [dependencies], "fallback": 1}}`. The value is hidden
  while they do not hold and the car runs `fallback`.
- top-level `conditions`: `id`, `title`, `guide` (how to meet it),
  `restartGuide` (while it waits for the next start), `unsupportedReason`.

`GET /v1/kova-params` keeps every earlier field as it was (KovaLink 1.0.37
shows the same) and adds, for every setting:

| field | value |
|---|---|
| `visibility` | `shown`, `conditionHidden` (a condition is `unmet` or `pendingRestart`) or `unsupported` (this car or release cannot). Never `hidden`: KovaLink 1.0.37 does not draw a setting with `visibility: hidden` or `hidden: true` at all. A condition still `unknown` (no `CarParams` yet) keeps the setting `shown`. |
| `hiddenBy` | the dependencies that hide it, in definition order, each with its `state` |
| `guide` | `{ko, en}`: how to show it (only what does not hold now, in order) or why this car cannot; `null` when shown |
| `parent` | the key of the setting it is drawn under (its first setting dependency), or `null` |
| `hiddenOptions` | values hidden by their own conditions: `value`, `visibility`, `hiddenBy`, `guide` |
| `dependents` | keys of the settings that need this one; the `cruise.openpilot_longitudinal` switch lists what it brings |

and the document carries the definition's `conditions` table. Example
(openpilot longitudinal off, lane change off; kova_paramstree2_1208 — the former example, the road speed limit profile, is retired):

```json
{"key": "cruise.lane_change_speed", "value": 1, "visibility": "conditionHidden",
 "hiddenBy": [{"condition": "openpilotLongitudinalApplied", "setting": "cruise.openpilot_longitudinal", "state": "unmet", "title": {"ko": "openpilot 종방향 제어", "en": "Openpilot longitudinal control"}},
              {"setting": "steering.lane_change_mode", "in": [1, 2], "state": "unmet", "title": {"ko": "차선 변경 '조향 개입 시'·'자동'", "en": "Lane change 'On steering input' or 'Automatic'"}}],
 "guide": {"ko": "'차선 변경 속도 맞추기' 설정이 보이려면: ① 'openpilot 종방향 제어'를 켜고(P에서 정차) 다시 시동하기 ② '차선 변경' 설정을 '조향 개입 시'·'자동' 값 중 하나로 하기", "en": "..."},
 "parent": "steering.lane_change_mode", "hiddenOptions": [], "dependents": []}
```

`GET /v1/vehicle-info` `supportedFeatures[]` keeps `id`, `name`, `state` and
`reason` (the car conditions only, as before) and adds `guide`: the same
judgement and text as the setting, or the guides of its hidden values (for
example the lane change 'Automatic' on a car without a blind-spot monitor);
`null` when nothing hides it.

## Lab access key (kova_labkey_1204)

KovaLink shows a key button next to its VPN item. It adds kovapilot's lab
public key to the comma's SSH keys and shows the comma's host name to copy
(janpoo6427 2026-12-04). kovapilot carries the key in
`openpilot/kovapilot/config/lab_access_key.pub` (one line, a release may
change it). The comma's sshd reads the stock `GithubSshKeys` param
(`/data/params/d/GithubSshKeys`) as the `comma` user's authorized keys.

- Both routes need the owner token, `Authorization: Bearer <owner token>`, on
  Wi-Fi (HTTPS) and over the VPN. No request gets through without it, the
  plain loopback API included: 401 `authentication_required`.
- `GET /v1/lab-access` only reads, at any vehicle state.
- `POST /v1/lab-access/install` takes no body (a body is not read). It works
  offroad or stopped in Park with openpilot disengaged, the condition of the
  VPN registration; otherwise 409 `lab_access_offroad`. It removes each line
  whose key (type word and base64 key data) is listed in
  `lab_access_keys_retired.pub`, appends the current key line when no line
  holds that key (after a `\n` when the file does not end with one), saves the
  result with one `Params.put` and reads it back. Every other byte stays: the
  other keys (a key with the same comment too), options, comments, line ends,
  order and lines that cannot be read as a key. A line is never picked by its
  comment. With the key already there it writes nothing and answers
  `added: false`. With `SshEnabled` off it turns SSH on after the key is saved,
  never after a failed save.
- 503 `lab_access_unavailable`: kovapilot's key files are missing or wrong,
  or the comma's keys cannot be read, saved or read back the same.
- Nothing adds the key by itself (no boot, start or timer). When the settings
  screen fetches the GitHub keys again or removes them, the key stays
  `missing` until the owner installs it again.

Both answer 200 with `Cache-Control: no-store`:

```json
{"key": {"state": "installed", "comment": "openclaw-kova-device", "fingerprint": "SHA256:U58bSa6oK3EGyBts1ipHk8ZOxgBP8EbGvea0+mX8uXA"},
 "ssh": {"enabled": true, "user": "comma", "willEnable": false},
 "hostname": "comma-1a2b3c4d",
 "tailscale": {"state": "connected", "dnsName": "comma-1a2b3c4d.tail1234.ts.net", "ipv4": "100.101.102.103"},
 "canChange": true,
 "changed": {"added": true, "replaced": 0, "sshEnabled": false}}
```

- `key.state`: `installed` (the current key and no retired key), `missing`
  (neither) or `outdated` (a retired key is still there, with or without the
  current key; install replaces it). After an install the Gateway reads the
  keys again and answers 200 only when they are `installed`, else 503.
- `key.comment`: the comment of kovapilot's key line (`openclaw-kova-device`).
  `key.fingerprint`: `SHA256:` and the base64 SHA-256 of the key data without
  `=`, as `ssh-keygen -lf` prints it.
- `ssh.enabled`: `SshEnabled`; `ssh.user`: `comma`; `ssh.willEnable`: not
  `enabled` (install turns SSH on).
- `hostname`: the comma's host name (`socket.gethostname()`), `null` when it
  cannot be read or is empty.
- `tailscale`: `null` on a Gateway without the VPN. Else `state` as in
  `GET /v1/vpn`, `dnsName` the `Self.DNSName` of the last
  `tailscale status --json` without its final dot (`null` when empty) and
  `ipv4` the VPN IPv4 of the same status (`null` when none).
- `canChange`: the install condition above.
- `changed`, install only: `added` (the key line was appended this time),
  `replaced` (retired key lines removed this time) and `sshEnabled` (SSH was
  turned on this time).

To change the key in a release, move the old line of `lab_access_key.pub` to
`lab_access_keys_retired.pub` (one key line each, as it was) and put the new
key line in `lab_access_key.pub`. The next install on each comma replaces the
old line; until then `key.state` is `outdated`. The current key must not be
listed as retired (the tests check both files).

## Optional bearer authentication

On a comma running this branch, switch the vehicle off and open an interactive
terminal as the regular device user. From `/data/openpilot`, run the setup:

```sh
cd /data/openpilot
bash tools/kovapilot/kovalink_gateway_setup.sh
```

The launcher uses the AGNOS Python environment used by manager. It can also
prepare the packages if the offroad boot process has not finished. It uses
the operator's token and verifies the bearer configuration. Later boots
reuse the same registration.

For the initial setup, generate a random token in your password manager with
64 lowercase hexadecimal characters (32 random bytes). Paste it into the
hidden prompt. Both preparation paths use the device's `uv` and the bundled
AGNOS wheels to install only Gateway packages into `/data/kova/gateway/python`.

On the phone, use a KovaLink build with authenticated Wi-Fi support. From
**장치 연결**, select the discovered device and use the token and public
certificate pin from setup. After the TLS listener binds, the Gateway
announces `_kovalink._tcp` through Avahi on the same device interface. If the
network blocks discovery, use **IP로 연결** with the address on the comma
screen. The phone needs a network route to that address.

The tool generates these files under `/persist/kova/gateway`. If the Gateway
was already running, restart comma after adding this configuration. When
that directory exists, the Gateway requires a valid bearer configuration to
start its Wi-Fi listener.

- `server.pem` contains the device TLS certificate and any certificate chain.
- `server.key` contains the matching private key.
- `token.sha256` contains the lowercase hex SHA-256 of the ASCII bearer token.
  The token itself is 64 lowercase hex characters from 32 random bytes.

The private key and digest must be owned by the Gateway process user with mode
`0600` or more restrictive. Use a trusted channel to provision the client token
and the device certificate or public-key pin. Restart the Gateway after changing
or removing this configuration to revoke an old token.

Enter the comma's current Wi-Fi IPv4 address as the Gateway host. For example,
with `192.168.43.20`, HTTP APIs use `https://192.168.43.20:8082` and telemetry
uses `wss://192.168.43.20:8082/v1/telemetry`. HTTP and WebSocket handshakes
require `Authorization: Bearer <token>` in bearer mode, including
`GET /v1/health`.
Clients must authenticate the server before sending the token. Use the
trusted certificate with an IP SAN matching the current address, or an
explicitly provisioned device identity pin if the client supports it. After an
IP change, a client using standard IP SAN validation needs a certificate for
the new address.

KovaLink verifies the provisioned public-key pin before sending the bearer
token. Finder results identify candidate endpoints. Registration still needs
the trusted pin and token.

## Refreshing the boot packages

When the Gateway dependency group changes, export its locked requirements.
Download its CPython 3.12 Linux arm64 wheels into an empty staging directory
and replace the files under `openpilot/kovapilot/gateway/wheels/agnos` with
that set. Keep the wheel archives intact so their package metadata and
licenses stay with the distribution.

```sh
requirements=$(mktemp)
wheel_staging=$(mktemp -d)
uv --offline export --frozen --only-group kovalink-gateway --no-emit-project \
  --format requirements-txt > "$requirements"
uv run --no-project --with pip python -m pip download --require-hashes \
  --only-binary=:all: --implementation cp --python-version 3.12 --abi cp312 \
  --platform manylinux_2_28_aarch64 --platform manylinux2014_aarch64 \
  --dest "$wheel_staging" -r "$requirements"
```

| Endpoint | Contract |
| --- | --- |
| `GET /v1/health` | Gateway version and connection scope |
| `POST /v1/owner/pair` | Automatic Wi-Fi, offroad: show a six-digit owner code on the comma |
| `POST /v1/owner/confirm` | `{"code"}` from the comma screen; returns the owner token once |
| `GET /v1/kova-params` | Settings document and device state |
| `POST /v1/kova-params/update` | Revision-checked settings update |
| `GET /v1/vehicle-info` | Read only: recognized vehicle, supported features, running driving model |
| `WS /v1/telemetry` | Flat scene JSON at up to 20 Hz when a fresh carState is available |
| `POST /v1/stream` | SDP answer for a single road or wideRoad camera offer |
| `GET /v1/git/status` | Current branch, head, upstream, local changes, updater state, Park, last change |
| `GET /v1/git/branches` | Refreshes origin branch refs, then returns their commits |
| `GET /v1/git/log?limit=20&cursor=0[&branch=<origin branch>]` | HEAD history (or a fetched origin branch's) and next offset |
| `POST /v1/git/plan` | Validated switch or reset preview |
| `POST /v1/git/switch`, `POST /v1/git/reset` | Operation-specific preview aliases |
| `POST /v1/git/apply` | Change the checkout in place to a reviewed branch or commit, at any vehicle state |
| `POST /v1/device/restart` | Ask manager to reboot the device, at any time |
| `GET /v1/lab-access` | Owner token: lab access key state, SSH, host name and VPN address (read only) |
| `POST /v1/lab-access/install` | Owner token, offroad or in Park: add kovapilot's lab access key to the comma's SSH keys and turn SSH on |

Telemetry frames include `schemaVersion: 2`, `monotonicTimeNanos` and
`speedMps`. The frame can also include gear, turn signals, brake status,
steering angle, cruise set speed, engagement and model geometry.
Stale source data is omitted. Model geometry is display only and uses the
app frame: `x` forward, `y` left, meters rounded to cm (schema 1 sent the
model's right-positive `y`): `plannedPath`, `laneLines` (`index` 0-3 far left
to far right, `probability`, `points`; lines under 0.2 are left out),
`roadEdges` with `roadEdgeStds` (both edges or none) and `modelFrameId`. Camera signaling takes `sdp` and `cameras`.
The proxy sends the daemon an allowlisted request with empty cereal bridges.

`GET /v1/vehicle-info` (schema 1, same access as `GET /v1/kova-params`):
`selectedVehicleName` is the `carFingerprint` of this drive's `CarParams`
(`vehicleSource: auto_fingerprint`), else of `CarParamsPersistent`
(`last_route`), else `null` (`unknown`; also when the car was not recognized).
`supportedFeatures` lists every `kova_params.json` setting (`name` = its Korean
title) plus `cruise.openpilot_longitudinal` (`name: null`) with `supported`,
`unsupported` or `unknown` from the vehicle conditions and a short `reason`.
`models` names a model as `<file>@<first 12 sha256 hex>` only when the modeld
pid in `KovaModelProvenance` is alive with the same `/proc` start time, a
`modelV2` arrived within 1 s after that model was loaded and started running,
and `modelV2.big` matches; otherwise names are `null` and states `unknown`.
Offroad: `running: none`, `modelV2Fresh: false`, both `not_loaded`. Example
responses: `openpilot/kovapilot/tests/fixtures/vehicle_info_*.json`.

Model display names (kova_modelname_1202, janpoo6427 2026-12-02; added beside
the fields above, which keep their meaning):

- `models.local` / `models.big` also carry `displayName` (string or `null`),
  `nameStatus` (`verified` or `unknown`) and `provenance` (object or `null`).
- `models.displayName` / `models.nameStatus` are those of the running model
  (`null` / `unknown` while `running` is `none` or `unknown`).
- `nameStatus: verified` only when the model has a `name` under the evidence
  above and the sha256 modeld recorded after the load is in
  `openpilot/kovapilot/vehicle/model_names.json`: the big model by the sha256
  of `big_driving_tinygrad.pkl` itself (`source: egpu-release`), the local
  model by the sha256 of the `driving_supercombo.onnx` it was built from
  (`source: local-build`), read from `driving_tinygrad.pkl.kova_build.json`
  that the build writes, and only when that record names the sha256 of the
  pkl modeld loaded. A file name, a setting or a path never gives a name.
  Everything else is `displayName: null`, `nameStatus: unknown`.
- `provenance` (only for a model with a `name` whose whole sha256 modeld
  recorded): `file`, `sha256` (64 hex, the loaded file), `source`
  (`local-build` or `egpu-release`), `sourceFile` (`driving_supercombo.onnx`
  for local, else `null`), `sourceSha256` (the onnx sha256 for local, `null`
  when there is no matching build record, always `null` for big), `modelId`
  and `evidence` (`kind`, `repository`, `commit`, `title`, `url`, and the
  table's other evidence fields; both `null` when the sha256 is not in the table).
- Model files are hashed once by modeld after each load; requests and
  telemetry frames never hash or read a model file.

```json
"models": {
  "running": "big", "modelV2Fresh": true,
  "local": {"name": "driving_tinygrad.pkl@<first 12 hex>", "state": "loaded",
            "displayName": "Cheddar Model", "nameStatus": "verified",
            "provenance": {"file": "driving_tinygrad.pkl", "sha256": "<sha256 of the pkl built on this comma>",
                           "source": "local-build", "sourceFile": "driving_supercombo.onnx",
                           "sourceSha256": "350a47ea…", "modelId": "c8198a2a-…/16384",
                           "evidence": {"kind": "upstream-commit", "repository": "commaai/openpilot",
                                        "commit": "b3ab22efe…", "title": "Cheddar Model  (#39255)", "url": "https://github.com/commaai/openpilot/commit/b3ab22efe…"}}},
  "big": {"name": "big_driving_tinygrad.pkl@e62c2ae933bd", "state": "running",
          "displayName": "Fairy Tale Model", "nameStatus": "verified", "provenance": {"…": "…"}},
  "displayName": "Fairy Tale Model", "nameStatus": "verified"
}
```

If Git cannot inspect the working tree, status and previews return
`dirtyKnown: false`. Previews compare committed snapshots and can show the
file count with local changes still unknown.

Git plans refresh origin before resolving an `operation` of `switch` or
`reset` against the current remote branch refs. Fetches update only
`refs/remotes/origin/*`; the checkout and `FETCH_HEAD` are left in place.
If a fetch fails or reaches its deadline, the request returns `git_unavailable`.
Reset previews also require a full `commit` SHA reachable from the selected
origin branch, which may be another branch than the one the comma is on: an
older commit of another branch is reached in one change (janpoo6427
2026-11-30). `GET /v1/git/log?branch=<name>` lists that branch's history.
Plans return the target, current HEAD, local changes (`dirty`, `dirtyCount`,
up to 20 `dirtyFiles`), affected file count, restart requirement, `guarded`
(the target's launch script goes back by itself when it does not come up; an
older commit without it cannot be changed from KovaLink again) and a digest.
`mutationEnabled` says whether the comma takes a change from this client: bearer
authorization over Wi-Fi or native loopback, an idle updater and no change
running. With automatic updates off a change is taken also when `updated` is
not running and left another state (it is stopped while driving, janpoo6427
2026-12-01). There is no vehicle condition. Otherwise
`mutationBlock` is `authorization` or `updaterBusy`. `pullEnabled` (apps from
2026-11-28) answers the same.

`GET /v1/git/status` also reports `autoUpdate` (true, false; null when
unknown) and `stagedUpdate`: null when no downloaded version is ready, else
`{commit, branch, subject, commitTime, appliesOnRestart, blockedBy,
sameAsRunning}`. `blockedBy` is `pinned` or `autoUpdateOff` (then
`appliesOnRestart` is false). The launch script's check that `.git` did not
change after the overlay was made is not part of it.

A change runs in place (janpoo6427 2026-11-30, `gateway/link_switch.py`), in
its own process at the lowest CPU and I/O priority, so it continues if the
gateway restarts. There is no download beside the checkout and no backup:

1. fetch the selected origin branch, then the submodule commits the target
   records. A failed fetch leaves the folder as it was (`fetchFailed`,
   `submoduleFetchFailed`, `targetMissing`).
2. write the commit that ran as one line (`<git dir>/kova_link/previous`, kept
   from the first change until a good start) and copy the change code beside it
   (`guard.py`).
3. `checkout --force -B <branch> <commit>`, `reset --hard`, `clean -fd`,
   `submodule sync` and `submodule update --init --recursive --force`, the same
   reset and clean inside every submodule, then the target's LFS files. Ignored
   build outputs, `/data/params` and `/data/media` stay. A failure here puts the
   previous commit back (`switchFailed`; `restoreFailed` if that also failed).
4. set `UpdaterTargetBranch` so the overlay updater does not stage the previous
   branch before the restart.

Pin (janpoo6427 2026-11-30, decision B): a commit that is not the head of its
origin branch when it is picked (`reset` to an older commit; `switch` and the
head are never pinned) is written to `<git dir>/kova_link/pinned`
(`<commit> <branch>`). While the folder runs that commit the overlay updater
neither checks nor downloads (`skipping update, pinned by KovaLink`), does not
mark a download that finished meanwhile ready, and the launch script does not
swap in `finalized` (`kova_link_pin`). Picking the head of a branch removes the
pin; a change by hand (another HEAD) ends it too. Every change, pinned or not,
first drops an overlay update downloaded before it (removes
`finalized/.overlay_consistent`, `UpdateAvailable` false). The pin before the
first change is kept with `previous` (`previous_pin`, `-` = none) and a
rollback restores it. The status reports `pinned` (`{commit, branch}` or
null); plans report `pins` and `pinHonored` (false: that commit's own updater
and launch script do not know the pin, so it is updated as before).

The status `maintenance` reports `queued` (changing now), `staged` (changed;
the comma runs it after a restart), `verifying` (started after a change),
`installed`, `failed` with `reason`, or `rolledBack` with `reason`
(`buildFailed`, `startTimeout`), `rolledBackFrom` and `detail` (the processes
that died). `parked` says whether the comma is offroad or stopped in Park with
openpilot released: KovaLink asks to restart only then and says to restart in
Park while driving (decision 1 A). Running processes keep the files they
loaded; a process that starts or imports later reads the new files.

On the next start the launch script sees `previous`, builds with
`KOVA_LINK_BUILD_GUARD=1` (no error screen) and, when the build fails, puts the
previous commit back and starts again. After a build it starts
`guard.py watch`: openpilot is up when every process manager started stays
alive (or ended with 0) for 10 s within 180 s of `managerState`; then the
change is `installed` and `previous` is removed. Otherwise it waits until
modeld, card and controlsd are not running, puts the previous commit back and
reboots. The overlay updater (`updated`) runs offroad only again; its staged
updates are skipped after an in-place change because `.git` is newer than
`.overlay_init`. The status and branch APIs avoid changing Git refs while a
change is running.

Telemetry frames also carry, display only:

- `navigation`: `source` (`carrotV2` = carrot modified TMAP over WebSocket v2 on TCP 7714,
  `carrotLegacy` = UDP 7706, cameras only, or `none`), `appVersion`, `lastReceivedAgeMs`, and for
  v2 `guidanceActive` and `offRoute` (from navcamd `kovaNavigation`, sent while it is under 1 s old).
- `tbt` (v2 with a current guide point): `maneuver` (KovaLink sign from the TMAP turn code, `unknown`
  for rotaries and toll gates), `turnType`, `distanceMeters`, `mainText`, `roadName`, `nearDirection`,
  `nextManeuver`/`nextTurnType`/`nextDistanceMeters` (from the car)/`nextRoadName`,
  `remainingDistanceMeters`, `remainingSeconds`; `speedLimitKph` is the app road speed limit.
- `laneGuidance` (v2 while the app shows a lane picture, kova_navlanefix_1203): one
  `{"directions": [...], "recommended": bool}` per lane, left to right, the KovaLink `LaneGuide`.
  From navcamd `kovaNavigation` `laneTurnInfo` / `laneAvailable` (the app's `lane_current` `turn_info[]` /
  `available[]`, kept only with `laneValid` and `laneCount` values each, dropped with the lane count
  after 2 s): `directions` from the TMAP SDK arrow bits (1 `uTurn`, 2 and 4 `left`, 8 `straight`,
  16 and 32 `right`; KovaLink has no side arrow, other bits are left out; that the app sends these bits
  is not checked against a drive log), `recommended` when `available` is above 0 (carrot). Left out
  when the app shows none (`laneVisible` false) or sent none that fits; KovaLink reads a missing field
  as no lanes. No lane is sent as the car's lane (`currentLane` follows the guidance, kova_navlane_1203).
- `autoLaneChange`: `setting` (`on`/`off`/`unknown`), `laneChange` (modelV2 lane change state),
  `direction`, `auto` (`modelV2.meta.kovaAutoLaneChange` when the build has it, else `unknown`),
  `blindSpotLeft`/`blindSpotRight` and `blindSpotFresh` (`null` when the build has no such field).
- `clusterLaneChange` (kova_lcdisplay_1205, janpoo 2026-12-05): `{"leftArrow": bool, "rightArrow": bool,
  "leftTargetLane": bool, "rightTargetLane": bool, "leftAvailable": bool, "rightAvailable": bool}`. The first four are the
  lane change display the Hyundai CAN-FD cluster gets (`carControl.hudControl` `left/rightLaneChangeArrow` and
  `left/rightLaneChangeTarget` as they are, decided once in `openpilot/kovapilot/hud/lane_change_display.py`): while
  openpilot steers (`carControl.latActive`) the arrow on the side of the driver's turn signal (both with the hazard lights)
  and the target lane of a started lane change (`laneChangeStarting`, its direction only; waiting, also while blocked, and
  finishing show none); all false without openpilot steering. `leftAvailable`/`rightAvailable` (janpoo 2026-12-05 16:38,
  the side lane color): a lane change to that side would be allowed now while openpilot steers, `carControl.latActive` and
  `hudControl.left/rightLaneChangeAvailable` (the decision the cluster LCA icon shows, `kovapilot/hud/lane_display.py`
  `lane_change_available`); false without openpilot steering. Sent only with a carControl under 0.5 s old and valid; a frame
  without it comes from an older kovapilot or a stale carControl, so the app draws none of it then. Example:
  `"clusterLaneChange": {"leftArrow": true, "rightArrow": false, "leftTargetLane": true, "rightTargetLane": false,
  "leftAvailable": true, "rightAvailable": false}`.
- `sectionAverage` (kova_sectionavgimpl_1213, janpoo 2026-12-13 10:05:12 '7.B'): the section enforcement zone average of navcamd
  `kovaNavigation.sectionAverage` while in a zone (also while a gap is bridged by wheel distance), sent with a `kovaNavigation`
  under 1 s old; the key is left out outside a zone. `{"limitKph": int, "targetAverageKph": int (limit - 2), "averageKph": number
  (one decimal, actual speed basis) | null, "averageSource": "car" (0x4B4 / 1.03) | "comma" (counted from a seen start) | null,
  "remainingM": int | null (the app's), "elapsedS": number | null, "traveledM": number | null (both only from a seen start),
  "targetKph": int | null (within [limit x 0.8, min(set speed, limit + 20)]), "state": "ok" | "cannot_meet" | "start_unknown" |
  "unknown", "applied": bool}`. Stage 1 shows it only: `applied` is always false (the car keeps the limit cap). The app's own
  average fields are recorded in `kovaNavigation` only, not sent. A frame without it comes from an older kovapilot or no zone.
  Example: `"sectionAverage": {"limitKph": 80, "targetAverageKph": 78, "averageKph": 83.4, "averageSource": "car",
  "remainingM": 3000, "elapsedS": 120.0, "traveledM": 2000.0, "targetKph": 97, "state": "ok", "applied": false}`.
  KOVA: 구간 안일 때만 보냄(밖이면 키 없음), 1단계는 보기만(`applied` 늘 false), 앱 평균 칸은 보내지 않음.
- `drivingModel` (kova_modelname_1202): `{"running": "big" | "local" | "none" | "unknown",
  "displayName": string | null, "nameStatus": "verified" | "unknown"}`, the running model of
  `GET /v1/vehicle-info` (same evidence and name table), worked out at most once a second. A frame
  without it comes from an older kovapilot (show no name). `GET /v1/vpn/device` carries it in its
  `telemetry` frame too. Example: `"drivingModel": {"running": "big", "displayName": "Fairy Tale Model",
  "nameStatus": "verified"}`.

`GET /v1/git/status` also returns `restartEnabled`. `POST /v1/device/restart`
sets `DoReboot`, the same request as the device's Reboot button, and returns
HTTP 202 `{"restarting": true}`. It needs the same authorization as apply
and nothing else (janpoo6427 2026-11-27): it works offroad, with the vehicle
on and while driving, where it ends steering and longitudinal control at
once, and while an update is written. Without authorization it returns 403
`restart_blocked`. The launch script installs only an update that was
finalized completely (`.overlay_consistent`), so a restart during a download
or finalize keeps the installed version. A KovaLink change (status `staged`)
runs after that restart; a restart while it is still `queued` stops it, and the
next start builds and checks whatever the folder holds against `previous`.

Boot migrates old external Git LFS filter configuration to the included LFS
client when the external command is missing.
