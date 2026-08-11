# SDD ledger — plan: docs/superpowers/plans/2026-08-11-camera-streaming.md

Branch: camera-streaming (in-place, NOT a worktree — Xcode project references
absolute paths in the main working tree, so Task 7's build verification requires
files at their normal locations).
MERGE_BASE: 141afd6209ee8509cc0176608209980be35792cd

Task 1: complete (commits 31d9d8a..b70fee4, review clean — spec ✅, quality Approved)
Task 2: complete (commits b70fee4..5333feb, review clean — spec ✅, quality Approved)
Task 3: fix round 1/5 (2 addressed, 0 open — path.sep boundary guard; ws===sender direction check; commits 98e916f..acfe64e)
Task 3: complete (commits 5333feb..acfe64e, review clean after 1 fix round)
  - Controller verified traversal empirically: raw `..` via --path-as-is => 403
    Forbidden (guard fires); plain curl => 404 because curl normalizes the URL
    client-side so the server sees /package.xml, absent from camera_server/.
    Legit /camera.js => 200. No traversal returned file content.
  - Plan text synced to both fixes in commit 99a9daf.
Task 4: minor (deferred): saveCamera() localStorage.setItem is unguarded — throws
  DOMException in private browsing/disabled storage. In startCamera it is inside the
  outer try, so it surfaces as a misleading "Could not open the camera" after a
  successful open; in applyCameraChange it is an unhandled rejection. Fix = wrap in
  try/catch like loadSavedCamera already does. (sender.html saveCamera)
Task 4: minor (deferred): ws is never nulled on close, so during the 3s reconnect
  window `ws?.send()` passes the optional-chain check and throws InvalidStateError
  synchronously inside stopStream(), leaving buttons in a stale state. Fix = guard on
  ws?.readyState === 1 as server.js safeSend does. (sender.html stopStream)
Task 4: fix round 1/5 (3 addressed, 0 open — saveCamera used live-track id captured before
  populateCameras(); all three selects snapshotted+reverted; !pc branch wrapped in try/catch;
  commits 03f8da0..6d1c08c). Plan text synced in 6e01fd2, verified matching.
Task 4: complete (commits acfe64e..6d1c08c, review clean after 1 fix round, 2 minors deferred)
Task 5: complete pending review (commit 01cb930)
Task 6: complete pending review (commit 6828324) — swiftc -parse clean; full iOS
  compilation NOT verified (no .xcodeproj in repo), deferred to human in Task 7.

Controller-run branch-wide verification (evidence no per-task reviewer could produce):
  - Zero Python files touched across branch (git diff vs merge-base).
  - Exactly 11 intended files changed, no strays.
  - npm test 3/3 pass.
  - No Chinese characters in camera_server/ or RobotCameraView.swift.
  - Ports 6789/63352 appear nowhere in new code.
  - Live end-to-end signaling test against the real server: all 8 assertions pass —
    receiver_ready, camera_info relay, offer, answer, bidirectional ICE routing,
    stream_stopped, sender_disconnected, AND a spoofed camera_info sent BY the receiver
    was correctly dropped, empirically confirming Task 3's direction-enforcement fix.
Task 5: minor (deferred): stream_stopped does not clear video srcObject, leaving a frozen
  last frame behind the (opaque) status overlay. Harmless today; becomes visible if any
  future path hides the status. Fix = set remoteVideo.srcObject = null. (receiver.html)
Task 5: minor (deferred): ontrack does not guard streams[0] being undefined. Latent only —
  sender.html always calls addTrack(track, localStream), so streams is never empty today.
  (receiver.html ontrack)
Task 6: fix round 1/5 (1 addressed pending re-review — updateUIView now reloads on
  tokenChanged || urlChanged, lastLoadedURL recorded in makeUIView to avoid a double
  first load; commits 6828324..a8557b0). Plan synced in 9797f0f.
Task 5: fix round 1/5 (3 addressed, 0 open — pc.close() before reassign; viewport-fit=cover;
  thisPc identity guard on ontrack/onicecandidate/onconnectionstatechange; landed in e3fbdc1).
  NOTE: those receiver.html edits were swept into the coordinator's plan-sync commit because
  `git commit` staged them alongside the .md edit. Message amended (9797f0f -> e3fbdc1) to
  describe actual contents. Verified a8557b0 not orphaned by the amend.
Task 5: complete (commits 6d1c08c..e3fbdc1, review clean after 1 fix round, 2 minors + 1
  pre-existing race deferred)
Task 5: minor (deferred): pre-existing await race in the offer handler's SDP block — if a
  second offer replaces `pc` while the first handler is suspended at an await, createAnswer/
  setLocalDescription would run against the new connection and send a corrupted answer.
  Predates the fix (those lines untouched). Only reachable on rapid concurrent reconnects.
Task 6: fix round 1/5 (1 addressed, 0 open — re-reviewer independently traced 1 load each for
  first render / host-port change / retry tap; commits 6828324..a8557b0)
Task 6: complete (commits 01cb930..a8557b0, review clean after 1 fix round, 2 minors deferred)
Task 6: minor (deferred): didFinish writes loadFailed=false unconditionally, scheduling a
  no-op SwiftUI update on every successful navigation. Fix = guard on `loadFailed` first.
Task 6: minor (deferred): host string interpolated into the URL without percent-encoding.
  Malformed input mostly yields nil (handled), but `/` or `?` in the host parses oddly.
Task 7: review clean (spec OK, no Critical/Important). Controller independently verified the
  control path rather than trusting the report: whole diff removes exactly 2 lines (the old
  ARViewContainer call site and its empty updateUIView), all of initializeSocket/sendData/
  sendControlMode/startExperiment/stopExperiment/isTrackingAccurate/session(_:didUpdate:)
  present, UDP 6789 binding intact, AR view mounted-with-isHidden, web view lazy in
  `if showCamera`, ZStack order puts controls above video.
Task 7: minor (deferred): invalid camera port in Settings is silently discarded with no user
  feedback; field re-populates with the old value on next open. Matches the existing IP
  field's behavior, so not a new pattern. (TeleoperationApp.swift Save action)
Task 7: fix round 1/5 (1 addressed, 0 open — .padding() matches gear button; re-reviewer
  re-verified all control-path symbols untouched; commits 875bdae..b4ea94b)
Task 7: complete (commits e3fbdc1..b4ea94b, review clean after 1 fix round, 1 minor deferred)
Task 8: complete (commit d524d94, review clean — spec OK, quality Approved, 1 minor deferred)
Task 8: minor (deferred): serve-check evidence in the task-8 report is a summary table rather
  than raw curl output. Not overclaimed (controller independently ran the same checks), but
  not independently re-readable.
ALL 8 TASKS COMPLETE. Proceeding to final whole-branch review.

FINAL REVIEW attempt 1: TERMINATED by API network error (ENOTFOUND) after ~10 tool uses.
  It DID surface one real finding before dying: receiver.html has no WebSocket reconnect loop.
  Controller verified: receiver.html:149-150 only display text and give up; sender.html:307-310
  DOES reconnect. Root cause = spec error — the 3s loop lives in Target1.1's Flutter receiver
  (webrtc_receiver/lib/player_screen.dart:272), never in receiver.html, and the spec claimed it
  "ports as-is" so nothing ported it. RobotCameraView cannot cover it (only fires on page-LOAD
  failure; here the page loaded and the socket died later => no callback, no Retry button, dead
  page). Load-bearing: the plan's own Task 7 case 4 expects server-restart recovery.
  -> Task 5 fix round 2 dispatched. Spec corrected in 5ebc5a7.
  -> Salvage query sent to the terminated agent to recover any other findings before re-dispatch.
Task 5: fix round 2/5 (reconnect loop added; commit fc55e22). Controller INDEPENDENTLY verified
  auto-recovery against the real server: register #1 at t=10ms, socket died t=2s, retries at
  t=5s, register #2 at t=8s, restarted server logged "Receiver registered" — no manual action.
  Guarded timer (cannot stack), register inside onopen, stale overlay cleared, dead pc closed on
  both close and error paths.
FINAL REVIEW attempt 1 SALVAGE: recovered 4 more confirmed findings + area-completion map.
  Areas A (protocol coherence) and B (lifecycle) reported essentially complete — all 9 message
  types match across the 3 files; only background/foreground unverified. Areas C (state machine),
  D (iOS bad-input paths), E (deferred triage) NOT done -> re-dispatch scope.
  F1 CRITICAL: sender.html:181 QR/panel derive from location.hostname, which C2 forces to be
    'localhost' -> operator is told to type localhost into the phone, where it resolves to the
    phone itself. Controller verified real LAN addr is 192.168.0.78, visible only in the server
    terminal. Wrong 100% of the time. Collision between two things the spec author wrote.
  F2 Important: ws.send() unguarded at :465 (inside onicecandidate — silently aborts ICE) and
    :492; :337/:502 use ?. which still throws on a CLOSED socket. Wider than the deferred minor.
  F3 Important: no receiver_disconnected message exists; receiverReady never cleared when the
    phone leaves -> sender parks on "Establishing WebRTC connection..." forever.
  F4 Minor: rejected duplicate sender socket is left open but can never re-register (register is
    only sent from onopen) -> permanently dead page needing manual reload.
  -> ONE fix wave dispatched for F1-F4 (sender.html + server.js).
Task 4: fix round 2/5 (F1-F4 all fixed; commit 3692caf). /status now returns real LAN
  addresses [en0 192.168.0.78, utun6, utun9]; duplicate sender B rejected+closed then C
  registered after A left; sender received receiver_disconnected on phone close.
RULING (owner decision): CDN-hosted QR removed entirely rather than kept or vendored. The app
  has no QR scanner (TeleoperationApp.swift uses a typed IP field), so the QR was never readable
  by its consumer, and the CDN fetch fails on an isolated robot LAN — different behavior per
  machine for no benefit. Address panel retained and made more legible.
  -> Task 4 fix round 3 dispatched.
OPEN for owner: stopStream leaves localStream + tracks live and startBtn disabled, so the camera
  LED stays on after "Streaming stopped." Probably intentional (allows restart without reopening)
  but unconfirmed as desired operator-visible behavior. Needs a ruling.

FINAL REVIEW attempt 2 (scoped to unfinished areas): VERDICT "READY WITH FIXES".
  Constraints 1,2,3,7 independently confirmed pass. 9 new findings (0 Critical, 2 Important).
  Fix wave 1: commits 9edd3e7 (sender/receiver/server: C-1 startBtn recovery + track-ended
    handler, C-2 receiver wsSend, C-3 overlay states + srcObject clearing, C-8 qrcode-terminal
    removed -> deps now `ws` only, C-9 query-string order) and 39561c1 (iOS: C-4 jetsam +
    scenePhase recovery, C-5 URLComponents host validation + spinner).
  Controller independently verified: host validation rejects all dangerous forms (robot/pc,
    1.2.3.4/, robot?x=1, robot#frag, robot@evil.com, http://1.2.3.4, bare fe80::1) while
    accepting 192.168.0.101, [fe80::1], ROBOT_PC with port 3000 intact; live protocol test
    7/7 PASS including receiver_disconnected; all hard constraints clean; tests 3/3.
  Spec updated in 1cf4560 (receiver_disconnected documented; streamBtn claim retracted).

RETRACTION (controller error): the "streamBtn race bug" I carried into every task brief and into
  spec §10 DOES NOT EXIST. Both orderings were always guarded (sender.html:308 camera-first,
  :403 receiver-first) and the same guards are in the Target1.1 original (lines 203, 241). The
  claim came from an unverified 2026-08-08 session note, restated as fact without reading code.
  The reviewer was also right that it was never in this ledger — I asserted it in dispatch
  prompts only. Retracted in spec rather than deleted, so the error stays traceable.

Scoped re-review of fix wave: all 8 findings ADDRESSED, but found NEW Important breakage the
  wave introduced — the `ended` handler cannot distinguish a deliberate track.stop() from a
  hardware loss, so camera.js:71 stopping the old track on every SUCCESSFUL switch destroys the
  session (nulls localStream, closes pc, sends stream_stopped). Also the handler was attached
  once only, so unplug detection died after the first switch. Controller verified both halves.
  -> Fix round 5 dispatched (identity-guarded handler + re-attach on every acquisition).
Task 4: fix round 5/5 (regression ADDRESSED, 0 open — identity-guarded handler + watchTrack at
  all 3 acquisition sites; commit 4c80bea). Re-reviewer confirmed (a)(b)(c) and analysed task
  ordering under BOTH queued and hypothetical-synchronous `ended` dispatch: safe under queued
  (the spec'd behavior, and the only one any browser implements); the !pc path is safe under
  both because localStream is nulled before stop(). NEW BREAKAGE: none.
  Controller ran a simulation importing the real camera.js: successful switch -> 0 false losses,
  2nd switch -> 0, genuine unplug after TWO switches -> exactly 1 (proves re-attach), failed
  switch -> 0 additional. Both halves of the regression verified fixed.

FINAL STATE: all 8 tasks complete, final review clean after 2 fix waves + 1 regression fix.
  26 commits, 14 files. Hard constraints all PASS (no Python, no launch/setup/package.xml,
  deps = ws only, no control-port collisions, English-only). Tests 3/3. UDP 6789 path intact.
  REMAINING WORK IS HUMAN-ONLY: Xcode project + Info.plist ATS, colcon build on the Ubuntu
  robot PC, and the ranked hardware checklist (backgrounding the phone mid-stream is #1 risk).
