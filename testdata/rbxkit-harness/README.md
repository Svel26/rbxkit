# rbxkit test harness place

A controlled Roblox place whose entire DataModel is ground truth for
`rbx get` / `rbx watch` / `rbx tree` verification, plus an in-game script
that generates a deterministic event stream on a schedule.

Built 2026-12-28 in Studio (place "Place1", later published as the rbxkit
harness place) and verified in-process: all mutation schedules fire, the
player-character chain resolves, console prints `EXPECTED` lines.

## Files

- `build-place.luau` — idempotent scene builder (run in Edit mode; via the
  Studio MCP `execute_luau` tool or the Studio command bar).
- `RbxKitHarness.server.lua` — the mutation-generator script
  (`ServerScriptService.RbxKitHarness`, a server `Script`).

## Rebuilding

1. Open Studio, open the harness place (or any place).
2. Run `build-place.luau` (Edit mode), then create the `RbxKitHarness`
   script with the contents of `RbxKitHarness.server.lua`
   (`ServerScriptService.RbxKitHarness`).
3. File > Save to Roblox, File > Publish to Roblox.
4. Open the published place in the **Roblox player app** (not Studio Play —
   see "Why the player app" below), then `rbx attach`.

## Layout and ground-truth values

```
Workspace
├── Baseplate            Part 512x20x512 @ (0,-10,0), Slate, (90,90,90)
├── HarnessSpawn         SpawnLocation 12x1x12 @ (0,0.5,0)
├── TeamFixture          Team, Bright red, Score 42          [static]
└── Fixtures             Folder
    ├── HarnessInfo      StringValue "rbxkit harness v1 ..." [static]
    ├── PartFixture      Part  — STATIC: Size (4,6,8), Color (12,34,56),
    │                          Transparency 0.25, Anchored, CanCollide
    │                          false, Material Neon.
    │                          MUTABLE: Position (3-way cycle, 4 s).
    ├── WedgePartFixture WedePart 4x4x4 @ (20,5,-20), (200,30,30),
    │                          Transparency 0.5, WoodPlanks [static]
    ├── HumanoidFixturePart (2,2,1) @ (30,5,-20), Transparency 1
    │   └── Humanoid     Health 50 (MUTABLE, 4-cycle 10/90/30/70, 5 s),
    │                          MaxHealth 100, WalkSpeed 24, JumpPower 64
    ├── ModelFixture     Model
    │   ├── InnerFolder  Folder > DeepPart 1x1x1 @ (40,3,-20)   [static]
    │   └── NestedModel  Model > DeepPart2 1x1x1 @ (41,3,-20)   [static]
    ├── FolderFixture    Folder > SubFolder > SubFolderPart 1x1x1
    │                          @ (50,3,-20)                      [static]
    └── ValueFixtures    Folder
        ├── IntValueFixture                  -42 → {-42,-35,-28,-21}, 7 s
        ├── StringValueFixture               "rbxkit-harness" → {alpha,
        │                          beta,gamma,delta}, 11 s
        ├── NumberValueFixture               3.25 → 0..5 step 0.5, 2 s
        ├── BoolValueFixture                 true ⇄ false, 3 s
        ├── Vector3ValueFixture              (1,2,3) → (2k,1,1), 13 s
        ├── CFrameValueFixture               (4,5,6) → CFrame(3k,0,0), 19 s
        ├── Color3ValueFixture               (7,8,9) → {red,green,blue}, 17 s
        ├── ObjectValueFixture               → PartFixture (ref), [static]
        └── DoubleConstrainedValueFixture    1.5, bounds [0,10] [static]
```

Lighting (service, static): Ambient (25,51,77), OutdoorAmbient (100,100,100),
Brightness 3, ClockTime 14.5. `EnvironmentalThresholdIllumination` does not
exist on Lighting in current clients (hence `supported:false` at M1).

Workspace.FallenPartsDestroyHeight = -420 (static).

At play time the local player's character also exists:
`Players.<name>.Character.Humanoid.Health` is cycled by the harness (23 s) —
the canonical damage-like chain. Player join/leave fires naturally.

## Harness schedule (expected `property_changed` events)

| Period | Target | Change |
|---|---|---|
| 2 s  | NumberValueFixture.Value | 0 → 5 step 0.5, wraps |
| 3 s  | BoolValueFixture.Value | toggles |
| 4 s  | PartFixture.Position | 3-way position cycle |
| 5 s  | HumanoidFixture Humanoid.Health | 10/90/30/70 cycle |
| 6 s  | Fixtures.TempPartN | added, destroyed 3 s later (`instance_added`/`removed`) |
| 7 s  | IntValueFixture.Value | -42/-35/-28/-21 cycle |
| 11 s | StringValueFixture.Value | alpha/beta/gamma/delta cycle |
| 13 s | Vector3ValueFixture.Value | (2k,1,1) |
| 17 s | Color3ValueFixture.Value | red/green/blue cycle |
| 19 s | CFrameValueFixture.Value | CFrame(3k,0,0) |
| 23 s | player character Humanoid.Health | 10/90/30/70 cycle |

Every mutation prints `[RbxKitHarness] <target> -> <value>` to the server
console (Studio MCP `get_console_output` or the player's console) — cross-
check the rbxkit event stream against these lines.

## Verifying with rbxkit

```
rbx attach                                   # finds the player process
rbx tree --path Workspace.Fixtures          # tree shape vs. layout above
rbx get Workspace.Fixtures.WedgePartFixture.Color          # (200,30,30)
rbx get Workspace.Fixtures.PartFixture.Material            # Neon
rbx get Workspace.TeamFixture.TeamColor     # unsupported shape (3 keys)
rbx get Workspace.Fixtures.ValueFixtures.ObjectValueFixture.Value  # ref
rbx watch --paths Workspace.Fixtures.ValueFixtures.NumberValueFixture.Value --ndjson
```

Static properties (table above) are exact-match checks; mutable ones follow
the schedule — `rbx watch` events must match the console `EXPECTED` lines
in order, with old→new chains contiguous.

## Verification results (2026-12-28, client `52ce6b53b208434f`)

Verified against the published place running in the Roblox player app:

- `rbx tree` — exact match with the layout above, including live `TempPart`s.
- `rbx get` battery — static fixtures exact: WedgePart subclass inheritance,
  enums (Neon=288, WoodPlanks=528), Color3, Lighting ambient/brightness,
  HarnessInfo string, ObjectValue ref, UserId, CurrentCamera ref, and the
  3-key unsupported shapes. `FallenPartsDestroyHeight` offset corrected
  `World+0x290` -> `0x28C` (dump heuristic had matched the -500 default at
  0x290; the unique -420 property value lives at 0x28C — see the offsets
  file `verifiedLive` note); now reads -420.
- `rbx watch --ndjson --tree` (25 s) — every fast schedule verified:
  NumberValue (2 s, 12 events incl. the 5 -> 0 wrap), BoolValue (3 s),
  PartFixture.Position (4 s, 3-way cycle in script order), fixture
  Humanoid.Health (5 s, 10/90/30/70), IntValue (7 s), StringValue (11 s,
  delta -> alpha wrap), TempPart add/remove via tree events (3 added,
  2 removed; the third still alive at watch end). All old -> new chains
  contiguous, cycle order exact, cadence within 1 s of schedule.
- Player character chain — `Players.<name>.Character.Humanoid.Health`
  resolves through the `Character` ref; watch caught the 23 s schedule
  event (100 -> 30) plus live health-regeneration ticks (~1 hp/s), with
  continuous old -> new values.

## Why the player app (not Studio Play)

Studio's Play mode runs the game **in-process** (`RobloxStudioBeta.exe`);
no separate `RobloxPlayerBeta.exe` appears, and `rbx attach` (v1) matches
that process name only. Studio also runs a different client version
(`version-f5b76192db064e09` at time of writing vs. `52ce6b53b208434f` for
the player), which neither public offsets dump covers. Publishing and
opening the place in the Roblox player app gives a real player process on
the version rbxkit's offsets are verified for. A future rbxkit milestone
may add Studio attach (process-name + per-version offset probing) to close
the loop fully inside Studio.