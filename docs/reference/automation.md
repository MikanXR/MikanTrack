# Automation server

How to drive and inspect a running `MikanTrack.exe` over the automation server: a loopback TCP text channel for test scripts and AI tooling. It complements the headless self-tests and tools ([testing.md](./testing.md), [commands.md](./commands.md)), which cover code paths that need no running app. The server lives in `src/Automation/AutomationServer`. The line socket under it (`AutomationSocket`) and the pure text protocol (`AutomationProtocol`) compile in from MikanCommon, the same files MikanXR's editor uses ([build.md](./build.md)). The socket's log lines carry the label `Automation:`. `App::tick` polls it once per frame on the main thread, between frames, so commands run synchronously against app state. The protocol and the client script are MikanXR's, so a drive written for one app reads the same in the other (`NOTICE.md`).

---

## Enabling and port

The server is off by default. The channel drives and inspects the app, so any local process that reaches it owns the session, and a shipped session has no reason to be listening. It binds 127.0.0.1 only, and nothing persists it: there is no setting and no panel.

- `--automation-server` on the command line opens the listener for that launch
- `--automation-port=<n>` overrides the port and implies `--automation-server`, since a port with nothing listening is a trap

The default port is 21140, clear of MikanXR's 21120 and the VNyan automation plugin's 21130, so all three listen on one machine. A failed bind logs an error and the app runs on without the channel.

## Protocol

One client at a time. Commands are newline-terminated text lines (an optional trailing `\r` is stripped). Tokens split on spaces and tabs; a double-quoted span groups spaces into one token, with `\"` and `\\` escapes inside quotes.

Every command answers with one framed reply: a line holding the reply's content line count, then exactly that many content lines. A single value is `1` then the value. A success with nothing to say is just `0`. An error is `1` then one line `<namespace> <verb>: <message>`. An unknown namespace replies naming the valid namespaces. Nothing falls through silently, so a client awaits each reply and stays in sync.

Project actions land at the top of the next tick, the same deferral the UI's own Load Project and Close Project take, so a drive that opens or closes a project polls `app info` before acting on the new state.

## Commands

`help` lists every registered command.

### App control (app)

- `app info` replies two lines: `state MainMenu` or `state Project`, then `project <path>` for the loaded project file or `project none`
- `app open <projectPath>` loads a `project.json` on the next tick, as the File menu's Load Project does, and answers an error for a path that does not exist
- `app new <projectName>` creates a project folder under the projects root, loads it, and starts the guided setup flow's first prompt, as the main menu's New Project does
- `app resume` loads the last project, as the main menu's Resume does, and answers an error when there is none or its file is gone
- `app close` returns to the main menu on the next tick
- `app quit` requests a clean shutdown, the same path as the window close button. The reply goes out before the socket closes.

### Panels and torn-out windows (gui)

A panel dragged past the main window's edge becomes its own OS window, which ImGui calls a viewport. These windows are addressed by ImGui viewport id.

- `gui viewports` replies `<viewportId> <x>,<y> <width>x<height> <windowIds...>` per viewport, main viewport first. The rect is in desktop pixels when multi-viewports are on (window units on macOS, where a Retina display has two pixels to a unit, and `gui float` takes its position and size in the same units), and each window id is the stable part of a panel's ImGui name (the English title after `###`), quoted when it holds a space, so it pastes straight into `gui float`. A panel docked or floating inside the main window is listed under the main viewport, a torn-out one under its own OS window's viewport. The list reads the previous frame, so a `sleep:0.5` after a state change keeps a stale window out of it.

- `gui float <windowId> <x> <y> [<width> <height>]` undocks a panel drawn last frame and moves it to a position, which is how a drive reaches the state a hand drag would produce. A position outside the main window gives the panel its own OS window. The move applies right after the next frame's `NewFrame`, so poll `gui viewports` after it. Docking back is the drag a hand does, scripted: `input press viewport <id>` on the torn-out title bar, a couple of `input move viewport <id>` steps, then `input move` steps in main-window coordinates onto the target dock node's center, and `input release` there (the main-window form of the drag is under the drive loop below). The ids are the panel titles:
	- `"Stage View"`
	- `Settings`
	- `Log`
	- `Timeline`
	- `Pipeline`
	- `Inspector`
	- `Performance`

### Synthetic input (input)

Injected input is posted to SDL's own event queue stamped with the target window's id, so it travels the path a user's input does: the same backend, the same ImGui routing. A driven session is therefore evidence about the shipping input path rather than about a test-only shortcut. Every verb raises the target window first, since input only lands where the OS is delivering it. A window that already has the input focus is not raised again, because a repeated raise of a torn-out window makes ImGui refocus its viewport and close a popup the previous verb opened.

Mouse position is warped rather than fabricated, which moves the real cursor. ImGui's backend re-reads the OS cursor every frame whenever the pointer is not over one of our windows, and would overwrite a fabricated position before the widget under it saw the click.

The target is the main window, with positions in its client pixels. They are the pixels a screenshot holds, on a Retina display too, where the server converts them to the window units the system moves the cursor in. `input <verb> viewport <viewportId> ...` is every verb below aimed at a torn-out panel's OS window instead, with `viewport <viewportId>` from `gui viewports` in front of the verb's own arguments and positions in that window's client pixels.

- `input move <x> <y>` moves the cursor to a window client position
- `input click <x> <y> [left|middle|right] [clickCount]` moves, then presses and releases. Pass `2` as the click count for a double click.
- `input press|release <x> <y> [left|middle|right]` are the halves of a click, for drags and for widgets whose popup only survives while the button is held
- `input wheel <x> <y> <scrollY> [scrollX]` scrolls in notches
- `input key <keyName> [modifiers...]` presses and releases a key, and `input keydown` / `input keyup` are its halves, so a drive can hold a modifier across a mouse press, move, and release (`input keydown ctrl ctrl`, then `input keyup ctrl`; the modifier key names are `ctrl`, `shift`, `alt`). Names are `return`/`enter`, `tab`, `escape`, `backspace`, `delete`, `space`, the arrows, `home`, `end`, `pageup`, `pagedown`, `insert`, `f1` to `f12`, or a single printable character. Modifiers are `shift`, `ctrl`, `alt`, `gui`.
- `input text <text...>` commits text the way typing does, taking the raw untokenized rest of the line

Two things a warp cannot fake. A warped move often reports a zero relative delta, so anything driven by relative motion rather than by cursor position is unreliable under synthetic input. The Stage View's scene orbit reads ImGui's per-frame mouse delta, which is computed from successive cursor positions, so a `press`, a `move`, and a `release` across frames do orbit it. A `input key` press and release land in the same frame, so held-key behavior never accumulates.

After a drive works in one OS window (the main window or a torn-out panel), a click into another that follows a single `input move` is lost. Move twice in the new window (`input move`, `sleep:0.5`, `input move` a pixel over, `sleep:0.5`) before the first click there.

One caveat worth knowing when a click seems to vanish: an ImGui window's capture flags are computed at `NewFrame` and so describe the previous frame's cursor position. A click injected in the same command that moved the cursor is judged against where the cursor used to be.

### Screenshots (screenshot)

- `screenshot window [path]` writes the main window's back buffer (the whole UI) at the end of that frame's render, replying the absolute path once the capture lands. Default `mikantrack_window.png` in the working directory, overwritten each capture.
- `screenshot viewport <viewportId> [path]` writes a torn-out panel's OS window the same way, read between its render and its swap. The id comes from `gui viewports`, and the image is that window's client area, so its pixels are the coordinates `input ... viewport` takes. The main viewport's id captures the main window. A viewport that does not render that frame (closed, hidden, or minimized) answers with an error. Default `mikantrack_viewport.png`.

### Log access (log)

`log tail <lineCount> [minLevel]` replies the most recent log lines at or above the level, oldest first, from the Log panel's ring of the last 2000 lines. Levels are the logger's names:

- trace
- debug
- info
- warning
- error
- fatal

### Face profiles and the expression editor (face)

Registered by `FaceExprEditorWindow::registerAutomation` from `MainWindow`, the owning subsystem. Every value reads the frame the scene shows, under the Profile stage's live rule (a value is `none` until a frame of the current binding's generation arrives).

- `face profile`: the active profile's name, id, whether it is Auto, its variable and binding counts, and its compile error count
- `face rows`: one line per variable (`let <i> <name> = <expr> -> <value>`) and per binding (`out <i> <target> = <expr> -> <value>`), with ` error: <message>` appended to a row that does not compile
- `face edit let|out <index>`: opens the editor on that row, the Edit button's path. Refused under Auto and for a row the profile lacks.
- `face expr [<text...>]`: without text, the editor's text; with text, replaces it (the raw rest of the line, like `input text`), applied to the profile at once and to the field on its next draw
- `face value`: the row (`row let|out <i> <label>`), its value or `none`, its error message if any, and `reads` followed by the names it reads directly
- `face solo on|off`, `face revert`, `face close`

The commands after `edit` need the editor open and answer an error otherwise.

### Scene camera and gizmo (scene)

The Stage View's orbit camera, the one the free point of view looks through. Every form answers one line, `yaw <degrees> pitch <degrees> radius <meters> target <x> <y> <z>`, the target in world space. A negative pitch looks down from above.

- `scene camera`: the orbit as it is
- `scene camera set <yawDegrees> <pitchDegrees> <radius>`: sets the angles and the distance, the pitch clamped to 89 degrees either way
- `scene camera target <x> <y> <z>`: sets the point the orbit turns about, world space
- `scene camera frame`: aims the orbit at the head as the Frame head button does, with an error when the frame has no head
- `scene camera view front|back|left|right|top|bottom`: turns the orbit to look from that side of the avatar, the sides being the avatar's own, keeping the target and the distance

The view cube in the scene's corner is driven by `input`: a `press`, `move` and `release` across frames on it turns the orbit, and a `click` on a face turns it to that face over about 40 frames, so a drive sleeps a second or two before reading `scene camera` back.

The scene's transform gizmo edits one setting of the chain selected in the Retarget stage's settings. Every `scene gizmo` form answers two lines: `target <chain> <value> value <x> <y> <z>` or `target none`, then `handles <chain>` followed by the values that had a handle in the scene on the last frame. A value is `elbowHint`, `goalOffset`, `restElbow`, `restWrist` (meters in the rooted torso frame), `trim` (Euler degrees, a forearm's being its roll in x), or one of the custom pose's: `poseWrist`, `poseElbow` (arm lengths from the shoulder), `posePalm` on an arm or `poseHead` on the head (Euler degrees). The handles are the ones of the chains' mode, so a pose value has one only under `pipeline mode custom` on a pose that is not the built-in one.

- `scene gizmo`: the attached setting, its stored value and the selected chain's handles
- `scene gizmo select <chain> <value>`: selects the chain and attaches the gizmo to that setting, with an error for a value the chain does not have. `scene gizmo select none` detaches it.
- `scene gizmo set <x> <y> <z>`: stores the attached setting's value through the path a drag takes, which writes the rig's sidecar about three seconds later for a rig setting

A drag is driven by `input`: `press` on an arrow or a ring, `move` across frames, `release`, and `input key escape` before the release to cancel. The handles follow the live pose, so a drive that aims at one by pixel sets `pipeline mode custom` first, whose pose holds still, or reads a fresh screenshot right before the press.

### Camera video (video)

Which cameras' video the camera view shows ([architecture.md](./architecture.md), UI and Render). Every form but `video streaming` answers one line per camera, `camera <index> shown|hidden user on|off calibration on|off` (the user's choice and a calibration's grant, either of which shows the camera), then `prompt none`, `prompt show <cameraIndex>` or `prompt calibration`. The camera view follows on the next frame.

- `video status`: the lines as they stand
- `video request <cameraIndex>`: opens the Show Camera Video confirmation for a camera, as its pane's Show video button does, with an error while a video prompt is open
- `video show <cameraIndex>`: shows the camera's video without the confirmation, for a drive that has no reason to press through it
- `video hide <cameraIndex>|all`: hides a camera's video, or every camera's. A calibration's grant is not the user's to hide.
- `video dismiss`: closes the open video prompt, accepting nothing
- `video streaming`: the running streaming program's name (`OBS Studio`, `Streamlabs Desktop`), or `none`

The confirmation's hold-to-preview button is driven by `input press` on it, a screenshot, and `input release`.

### Performance panel (performance)

- `performance source`: `live` or `recording`, the number of samples charted and the newest or playhead sample's total (`recording samples 600 total 8.22`)
- `performance source live|recording`: sets the source, with an error when no replay is shown or the shown take carries no telemetry

### Pipeline panel (pipeline)

The Pipeline strip's stages and the selection the Inspector follows. A stage is named by its text id: a top-level stage by one word (`capture`, `fusion`, `imu`, `body`, `front`, `source`, `retarget`, `output`, `face`), a sub-stage under it (`front.arm`, `retarget.model`, `retarget.placement`, `retarget.chains`, `output.vmc`, `face.mic`, `face.blink`), and a camera's lane and its stages by camera index from zero (`capture.cam0`, `capture.cam0.hands`). A stage answers as one line, `<id> <state> | <value> | <reason>`, with the state one of `running`, `degraded`, `inactive`, `not-configured` and the two texts as the panel shows them in the active language.

- `pipeline stages`: a first line `shape multi|front cameras <n> shown live|replay`, then every stage of the project in pipeline order
- `pipeline status <stage>`: that stage's line, or an error for a stage the project does not have
- `pipeline selected`: the selected stage's line, or `none`
- `pipeline select <stage>|none`: selects the stage as a click on its box does, or clears the selection
- `pipeline view`: what the Stage View shows, as `camera all`, `camera <index>` or `scene <top-level stage>|none`, or in the split mode the camera part then the scene part (`camera all scene none`), then `mode follow|cameras|scene|split`, then on a scene `pov free` or `pov <cameraIndex>`, then `layout overlay|sidebyside` on the Retarget view, then `wizard` while a camera calibration wizard forces the cameras
- `pipeline view follow|cameras|scene|split`: sets the Stage View's mode and answers the same line
- `pipeline view overlay|sidebyside`: sets the Retarget view's layout, whatever the view shows, and answers the same line. A synthetic `input click` on a source bone in the Retarget view selects its chain, which `pipeline chain` then answers, and with `retarget` selected it moves the selection to `retarget.chains`. `retarget.placement` exists only in a multi-camera project
- `pipeline pin <stage>`: pins the stage as a double-click on its box does and answers its window id, `pin.<stage>`, which `gui float` and `gui viewports` use
- `pipeline unpin <stage>|all`: closes that stage's pinned window, or all of them
- `pipeline pinned`: one pinned stage per line, or `none`
- `pipeline access`: the IMU controllers present that this user may not open, live whatever frame is shown (`refused <n>`, then `device <path> <name>` for each), then the device access installer's state: `installer unsupported` off Linux, `installer running` while `pkexec` runs, or `installer <result> exit <code>` with the last result one of `none`, `succeeded`, `dismissed`, `notAuthorized`, `pkexecMissing`, `ruleFileMissing`, `failed`. Read only: no verb starts the installer, which asks for a password. `pipeline status imu` names the first refused controller in its reason
- `pipeline pov`: the scene's point of view (`pov free|<cameraIndex> matched yes|no`, the index counted from 0) and every choice with its availability (`choices free 0:available 1:noExtrinsics ...`)
- `pipeline pov free|<cameraIndex>`: sets it, with an error naming the reason for a camera that cannot be looked through
- `pipeline chain`: the chain selected in the Retarget stage's settings, by its id (`torso`, `head`, `leftArm`, `rightArm`, `leftHand`, `rightHand`, the chain block's keys)
- `pipeline chain <id>`: selects that chain and answers its id. Without an avatar only the two arms select
- `pipeline mode`: the chains' settings mode and the one the scene's avatar is posed from (`mode <tracking|rest|custom> shown <tracking|rest|custom>`). The scene takes the mode only while the IK chains stage is selected or pinned, and tracking otherwise
- `pipeline mode tracking|rest|custom`: sets it, with an error for rest or custom without an avatar
- `pipeline pose`: the custom pose the project shows, `pose <id> <name>`, the built-in one being `pose demo Demo`
- `pipeline pose list`: every pose, one `<id> <name>` a line, the built-in one first
- `pipeline pose select <id>|demo`: makes a library pose the project's, with an error for an id the library lacks
- `pipeline pose new <name...>`: a new pose at the default under that name, saved and made the project's
- `pipeline pose delete <id>`: deletes the pose's file, and a project that showed it shows the built-in pose
- `pipeline loss <torso|head|leftArm|rightArm>`: three lines: the stored policy (`stored hold <none|pipeline|timed> <ms> after <release|freeze|easeToRest> blend <ms>`), what the project's pipeline resolves it to (`resolved <front|position> hold ... after ... blend ...`, or `resolved position follows the arms` for the position torso), and the chain's state on the shown frame (`shown <lost|measured|held|frozen|resting>`, with ` blend <x>` while resting, or `shown none`)
- `pipeline loss <chain> after <release|freeze|easeToRest>`, `pipeline loss <chain> hold <ms>`, `pipeline loss <chain> blend <ms>`, `pipeline loss <leftArm|rightArm> rise <ms>`: set that field of the chain's stored policy. `rise` is an arm's ease out of rest, and the policy lines carry it as `rise <ms>` after the blend. A hold on the head also makes its hold timed
- `pipeline goal <leftArm|rightArm>`: the arm chain's goal offset (`offset <x> <y> <z>`, with a note when the arm maps by bone angles, which has no goal) and the shown frame's wrist goal in world space (`shown goal <x> <y> <z>`, or `shown none`)
- `pipeline goal <arm> <x> <y> <z>`: sets the goal offset, meters in the rooted torso frame
- `pipeline limit <head|spine|leftWrist|rightWrist>`: that joint limit of the loaded avatar's rig in degrees, with a note when the project's pipeline applies none
- `pipeline limit <name> <degrees>`: sets it, 0 to 180, through the rig's edit path, which writes the avatar's sidecar file about three seconds later
- `pipeline mapping <leftArm|rightArm>`: the arm chain's stored mapping (`mapping boneAngles|boneAnglesThenIk`) and the weight the shown frame's solve ran at (`shown ikWeight <w>`, or `shown none`)
- `pipeline mapping <arm> <boneAngles|boneAnglesThenIk>`: sets it
- `pipeline fx <leftArm|rightArm> <elbowWeight|reachScale|ikWeight>`: three lines: the setting (`setting function|value value <v> expr <text>`), the text's compile state (`compile ok` or `compile error at <begin>..<end>: <message>`), and what the shown frame's solve took (`shown weight <w> raw <r> from function|value compiled yes|no`, or `shown none`)
- `pipeline fx <arm> <parameter> value <number>`: sets a plain value in 0 to 1
- `pipeline fx <arm> <parameter> expr <text...>`: sets the function to the rest of the line. A plain value with no text answers its `compile` line as an error on the empty text, which is not in force. The answer's `shown` line is the frame shown before the edit lands

## Client helper

`tools/automate.py` is the checked-in client: it connects (retrying a refused port until `--wait` seconds, default 20), sends each argument as one command, prints each framed reply, and exits nonzero on a connection failure or timeout. `--port` overrides the default 21140, `--delay` sets the pause between commands (default 0.1 s), and `--timeout` bounds each reply and `until` poll (default 60 s).

```
python tools/automate.py "app info"
python tools/automate.py "app resume" "until:app info:state Project" "screenshot window"
python tools/automate.py "gui viewports" "gui float \"Stage View\" 2000 100"
```

Three arguments run client-side instead of being sent:

- `ready` waits until the server answers `app info` (the connect retry already covers a fresh launch)
- `sleep:<seconds>` pauses that long instead of the default delay
- `until:<command>:<expected>` polls the command until a reply line starts with the expected text, so a drive waits for a state edge instead of sleeping out a worst-case budget

## The drive and verify loop

The standard way to verify a UI feature objectively: launch `MikanTrack.exe` with the channel on, drive it with commands, then read state back rather than assuming behavior. The exe runs from its own directory, as always.

```
cd build/Release && ./MikanTrack.exe --automation-server &
python tools/automate.py "app resume" "until:app info:state Project" "screenshot window"
python tools/automate.py "input click 400 300" "log tail 20 error" "app quit"
```

`--test-automation` covers the pieces that need no window: the tokenizer, the reply framing, and a loopback session against a server polled in-process on an ephemeral port. The window-bound namespaces (`gui`, `input`, `screenshot`) are verified by the drive above.

The tear-out round trip, the drive that checks the multi-viewport pass: float a panel outside the main window, capture and click its OS window, close it from its own close box, reopen it from the View menu, and drag it back onto the center dock. The viewport id is the one `gui viewports` reports after the float, and the menu item and dock target positions are read from a `screenshot window`.

```
python tools/automate.py "app resume" "until:app info:state Project" "sleep:1" "gui float \"Stage View\" 1800 200 640 480" "sleep:1" "gui viewports"
python tools/automate.py "screenshot viewport <id> C:/tmp/scene.png" "input move viewport <id> 320 240" "sleep:0.5" "input move viewport <id> 321 240" "input click viewport <id> 321 240"
python tools/automate.py "input move viewport <id> 622 14" "sleep:0.5" "input move viewport <id> 623 14" "input click viewport <id> 623 14" "sleep:1" "gui viewports"
python tools/automate.py "input move 167 14" "sleep:0.5" "input move 168 14" "input click 168 14" "sleep:0.5" "screenshot window C:/tmp/menu.png"
python tools/automate.py "input press viewport <id> 301 14" "input move viewport <id> 320 40" "input move viewport <id> 200 200" "input move 1000 400" "sleep:0.5" "input move 820 380" "sleep:0.5" "input move 800 365" "sleep:0.5" "input release 800 365" "sleep:1" "gui viewports"
```

The expression editor round trip, with an avatar loaded and a profile other than Auto active: open a binding in the editor, replace its function, read the value and the inputs it reads back, break it and read the error while `face rows` shows the row's error and the value still running, then revert. The screenshot after the float shows the editor torn out.

```
python tools/automate.py "face rows" "face edit out 2" "sleep:1" "face value" "screenshot window C:/tmp/editor.png"
python tools/automate.py "face expr smoothstep(0.2, 0.8, phone.eyeBlinkLeft)" "sleep:0.7" "face value" "face expr smoothstep(0.2, 0.8, phone.foo)" "sleep:0.7" "face value" "face rows" "face revert"
python tools/automate.py "gui float \"Expression Editor\" 1700 150 1180 720" "sleep:1" "gui viewports" "screenshot viewport <id> C:/tmp/editor_torn.png" "face solo off" "face close"
```

A handler that cannot answer straight away (`screenshot` waits for the frame to render) calls `AutomationServer::deferReply`, then answers later through `sendDeferredReply`. Nothing bounds that wait to the current frame, so a handler that defers owns arming its own answer.

Growth convention: when a feature adds automation commands, register the namespace in `AutomationServer::registerCoreNamespaces` (or from the owning subsystem) and add its section here.
