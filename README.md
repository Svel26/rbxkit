# rbxkit

**External Roblox automation toolkit for humans and AI agents.**

Scan any currently-open Roblox game, reconstruct the full instance tree (Dex-style)
**without injection**, watch live game state, see the screen, and act with
OS-level input — all read-only.

- ❌ No DLL injection
- ❌ No memory writes (read-only `ReadProcessMemory`)
- ❌ No executor required
- ✅ Full DataModel tree + property access (the "Dex menu", from outside the process)
- ✅ Live state watching (events: joins, health changes, instance add/remove)
- ✅ Computer vision (DXGI capture, color/template/blob detection)
- ✅ World → screen projection (uses the game's own camera CFrame from memory)
- ✅ OS-level input (foreground `SendInput` + background `PostMessage`)
- ✅ Declarative automation recipes (JSON) that AI agents can author

## Status

📐 **Docs-first.** Architecture, development guide, and roadmap are defined.
Implementation starts at [M0](docs/ROADMAP.md) — a spike that proves
attach → read DataModel → dump tree works on the current Roblox client.

## Documentation

| Doc | Contents |
|---|---|
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | Layers, module design, memory layout details, crate choices, data schemas, stealth notes |
| [docs/DEVELOPMENT.md](docs/DEVELOPMENT.md) | Setup, build/test workflow, conventions, offset maintenance, debugging guide |
| [docs/ROADMAP.md](docs/ROADMAP.md) | Milestones M0–M4, acceptance criteria, risks, backlog |
| [AGENTS.md](AGENTS.md) | How AI agents should use the `rbx` CLI (workflows, recipe authoring, troubleshooting) |

## Planned CLI surface

```text
rbx attach                                      # detect Roblox process + window
rbx tree [--path X] [--depth N] [--json FILE]  # Dex-style instance tree dump
rbx get <path> [property]                      # single value read, e.g. rbx get Workspace.Part.CFrame
rbx watch [--paths ...] [--ndjson]             # live event stream
rbx shot [--window]                            # screenshot (PNG)
rbx vision find --color #ff0000 | --template FILE
rbx project <path>                             # world position → screen coords (via camera memory)
rbx input key <K> [--hold MS] | rbx input click <X> <Y>
rbx run <recipe.json>                          # run an automation recipe
rbx api universe|place|servers [...]           # Roblox web API metadata
rbx offsets update                             # refresh offsets for the current client version
```

## Requirements (when implemented)

- Windows 10/11 (x64), Roblox player client (`RobloxPlayerBeta.exe`)
- Same elevation as the Roblox client (if Roblox runs elevated, run `rbx` elevated)
- Rust stable (MSVC toolchain) to build from source — see [DEVELOPMENT.md](docs/DEVELOPMENT.md)

## Disclaimer

Third-party automation technically violates Roblox's Terms of Use; accounts can be
restricted. Use an alt account if you care. rbxkit is read-only by design, which is
the stealthiest posture available (see the *Stealth* section of
[ARCHITECTURE.md](docs/ARCHITECTURE.md)).

## License

MIT (TBD at M4)