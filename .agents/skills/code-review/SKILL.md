---
name: code-review
description: >-
  Review an esphome-ratgdo pull request: its Python codegen and config validation, its C++ runtime and protocol code (door control, Security+ 1.0 and 2.0, dry contact, encoder, observables), its tests under tests/door_control, and its PR text. Use when asked to review, re-review or check a ratgdo PR or diff before it leaves draft.
---

# Reviewing esphome-ratgdo pull requests

esphome-ratgdo is an ESPHome external component, so ESPHome's review rules are the base and this skill
only adds what is specific to ratgdo. [`AGENTS.md`](../../../AGENTS.md) is the contributor guide and the
authority if this summary drifts from it; link to its sections in findings instead of restating them.
Where this skill and ESPHome's disagree for ratgdo code, this one wins.

## Load ESPHome's skills first

Read these from the ESPHome `dev` branch (the links return the text), or from
`.agents/skills/<name>/SKILL.md` in an ESPHome checkout.

| Skill | Use it for |
| --- | --- |
| [code-review](https://github.com/esphome/esphome/blob/dev/.agents/skills/code-review/SKILL.md) | the review checklist: memory, C++ and Python conventions, helpers, what not to raise |
| [embedded-memory](https://github.com/esphome/esphome/blob/dev/.agents/skills/embedded-memory/SKILL.md) | heap, containers, strings, PROGMEM, lambda captures |
| [component-codegen](https://github.com/esphome/esphome/blob/dev/.agents/skills/component-codegen/SKILL.md) | `to_code`, `cg.*` helpers, defines |
| [config-validation](https://github.com/esphome/esphome/blob/dev/.agents/skills/config-validation/SKILL.md) | schemas, `cv.*` validators, `FINAL_VALIDATE_SCHEMA` |
| [automations](https://github.com/esphome/esphome/blob/dev/.agents/skills/automations/SKILL.md) | triggers, actions, conditions |
| [silent-failure-review](https://github.com/esphome/esphome/blob/dev/.agents/skills/silent-failure-review/SKILL.md) | early returns, swallowed errors, ignored results |

ESPHome's `component-tests`, `breaking-changes` and `mipi-display-review` skills do not apply to ratgdo;
do not follow its pointers into them. Also skip its rules that only apply inside the ESPHome repo: the
shared-code scope rule, the YAML language freeze, `CODEOWNERS` and `tests/components/` coverage.

When the PR diff is already supplied, review that diff and skip the linked skills' repository discovery
steps (fetching a base branch, deriving the diff with git). Use git only when there is a checkout and no
diff.

## Check every ESPHome API against the minimum version

ESPHome adds helpers every release, and its skills above are written against `dev`, so a pattern they
recommend can be newer than what ratgdo supports. Read the current minimum from `esphome: min_version:` in
the YAMLs (`grep -n min_version base*.yaml static/*.yaml`); do not trust a number written anywhere else.
Security+ on ESP8266 has a higher minimum, in `validate_uart()` in `components/ratgdo/__init__.py`.

Every ESPHome API, helper, macro, codegen function (`cg.*`), validator (`cv.*`) or schema option the diff
uses must exist in that minimum release, not only on `dev`. To check, in an ESPHome checkout:

- `git show <min tag>:<path> | grep <name>` to see whether the release has it, or
- `git log -S <name> --oneline -- <path>` to find the commit that added it, then
  `git tag --contains <commit> --sort=version:refname | grep -v b | head -1` for the first release
  that ships it (the plain list is not in release order; the `grep` drops beta tags);
- or the release notes at https://esphome.io/changelog/.

If a helper the PR needs is newer, the PR either raises `min_version` in every YAML that sets it (the
root `base*.yaml` files and the board YAMLs in `static/`) in the same PR, or does not use the helper.
Flag it as blocking otherwise: an older ESPHome fails to build the config, or worse, builds it with
different behaviour.

## Which findings block

ESPHome's rule applies: only findings the diff introduces block; pre-existing ones are non-blocking.

## ratgdo checks

**Observables** ([AGENTS.md](../../../AGENTS.md#compile-time-observable-sizing)). Check every new
subscriber by hand: a plain `cg.HubFunction` where an `ObservingPublisher` belongs compiles, but the
hub drops the callback at boot and only logs an error.

**Memory.** On ESP8266 `.rodata` is RAM: const tables go in PROGMEM. The "Firmware size" comment on the PR
shows how flash and RAM change on five boards. It has no sections: when RAM grows on an ESP8266 board, ask
for v25iboard `.rodata` and `.data` compared with `main`, from the size output of a local build of each.

**Platforms** ([AGENTS.md](../../../AGENTS.md#framework-esp-idf-vs-arduino)). ESP32 builds are ESP-IDF
only: flag any Arduino API on an ESP32 path. ESP8266 builds are Arduino. UART, RMT and interrupt changes
must build on both.

**Door logic needs tests** ([AGENTS.md](../../../AGENTS.md#tests)). Tests model a soft-stop door, not a
constant-speed one; reject "door speed is constant" as a reason to dismiss an encoder edge case.

**The known_bug workflow**, per [AGENTS.md](../../../AGENTS.md#tests). The fix PR merges `main` before
removing its markers, so a newer tests PR cannot break the import. Flag a fix that edits a test's
expectations instead of removing its marker.

**No branching in tests.** A test with an `if` or a loop over different paths gets split into one test
per path.

**Keep race guards.** Retries, confirmations, debounces and one-command-at-a-time guards are there
because a real opener needed them. Do not suggest removing them as simplification, and flag a PR that
removes one without saying why it is safe.

**Door commands.** The last door command wins: a new press always replaces an unsent one, with no
replay of earlier presses (see _Door commands: the last press wins_ in `AGENTS.md` for the two decided
cases, two Toggles and a Stop then a direction). MOTOR_ON is optional; some Security+ 2.0 openers never send
it, so no logic may depend on it, and tests must cover the path without it.

**Security+ 2.0 queue.** A line that stays busy for 10 s flushes the whole queue. There is no
per-command age-out; do not ask for one. Findings that need a full Security+ 2.0 queue
(`CommandQueue::SIZE`, 10 non-door entries, plus the door slot) are not real cases: that depth means
something else is wrong, and a full queue already drops with a WARN.

**Python codegen.** Run `esphome config` on every affected board YAML
([AGENTS.md](../../../AGENTS.md#rule-zero-prove-it-works-before-opening-the-pr)).

**Board YAMLs.** The root board YAMLs are symlinks into `static/`, so board edits go in `static/`, and
shared edits in the root `base*.yaml` files. A new board needs a `static/` file, a root symlink and a CI
matrix entry ([AGENTS.md](../../../AGENTS.md#web-installer-and-static)).

**PR text** ([AGENTS.md](../../../AGENTS.md#pull-request-rules)). For a firmware behaviour change (C++
runtime, or codegen that changes the generated firmware), check the Testing section names the board,
protocol and head (the commit sha that was tested), and point to the
[`hardware-test`](../hardware-test/SKILL.md) skill when it does not; the PR stays in draft until then.
A docs-only or test-only PR reports the checks it actually ran.

## Reporting

List blocking findings first, each with the file and line, what goes wrong on a real door or board, and
the smallest fix. Then the non-blocking and pre-existing ones. Say plainly when there is nothing to block.
