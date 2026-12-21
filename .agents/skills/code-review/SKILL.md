---
name: code-review
description: >-
  Review an esphome-ratgdo pull request: its Python codegen and config validation, its C++ runtime and protocol code (door control, Security+ 1.0 and 2.0, dry contact, encoder, observables), its tests under tests/door_control, and its PR text. Use when asked to review, re-review or check a ratgdo PR or diff before it leaves draft.
---

# Reviewing esphome-ratgdo pull requests

esphome-ratgdo is an ESPHome external component, so ESPHome's review rules are the base and this skill
only adds what is specific to ratgdo. [`AGENTS.md`](../../../AGENTS.md) is the contributor guide; link
to its sections in findings instead of restating them. Where this skill and ESPHome's disagree for ratgdo
code, this one wins.

## Load ESPHome's skills first

Read these from the ESPHome `dev` branch. In an ESPHome checkout they are at `.agents/skills/<name>`.

| Skill | Use it for |
| --- | --- |
| [code-review](https://github.com/esphome/esphome/tree/dev/.agents/skills/code-review) | the review checklist: memory, C++ and Python conventions, helpers, what not to raise |
| [embedded-memory](https://github.com/esphome/esphome/tree/dev/.agents/skills/embedded-memory) | heap, containers, strings, PROGMEM, lambda captures |
| [component-codegen](https://github.com/esphome/esphome/tree/dev/.agents/skills/component-codegen) | `to_code`, `cg.*` helpers, defines |
| [config-validation](https://github.com/esphome/esphome/tree/dev/.agents/skills/config-validation) | schemas, `cv.*` validators, `FINAL_VALIDATE_SCHEMA` |
| [automations](https://github.com/esphome/esphome/tree/dev/.agents/skills/automations) | triggers, actions, conditions |
| [silent-failure-review](https://github.com/esphome/esphome/tree/dev/.agents/skills/silent-failure-review) | early returns, swallowed errors, ignored results |

Skip ESPHome's rules that only apply inside the ESPHome repo: the shared-code scope rule, the YAML
language freeze, `CODEOWNERS`, `tests/components/` coverage and the breaking-change labels.

## Check every ESPHome API against the minimum version

ESPHome adds helpers every release, and its skills above are written against `dev`, so a pattern they
recommend can be newer than what ratgdo supports. Read the current minimum from `esphome: min_version:` in
the YAMLs (`grep -rn min_version *.yaml static/*.yaml`); do not trust a number written anywhere else.

Every ESPHome API, helper, macro, codegen function (`cg.*`), validator (`cv.*`) or schema option the diff
uses must exist in that minimum release, not only on `dev`. To check, in an ESPHome checkout:

- `git show <min tag>:<path> | grep <name>` to see whether the release has it, or
- `git log -S <name> --oneline -- <path>` to find the commit that added it, then
  `git tag --contains <commit>` (the oldest tag listed is the first release that ships it);
- or the release notes at https://esphome.io/changelog/.

If a helper the PR needs is newer, the PR either raises `min_version` in every YAML that sets it, the
`static/` mirrors included, in the same PR, or does not use the helper. Flag it as blocking otherwise:
an older ESPHome fails to build the config, or worse, builds it with different behaviour.

## Which findings block

Keep ESPHome's rule: findings that block are the ones the diff introduces or changes. A real bug in
pre-existing code the PR does not touch is still worth reporting, marked as pre-existing and not
blocking. Do not ask for drive-by cleanup of untouched code.

## ratgdo checks

**Observables and subscriptions** ([AGENTS.md](../../../AGENTS.md#compile-time-observable-sizing)).
An entity fed by a generated hub function calls `use_publisher("<name>")`; a hand-written C++ subscriber
(a `subscribe_*()` call with a lambda) calls the matching `subscribe_<name>()` helper in
`components/ratgdo/__init__.py`. A new counted observable needs an entry in `COUNTED_OBSERVABLES`, a
counter field and a helper. A missing count drops callbacks silently at runtime; it never fails to
compile, so check every new subscriber by hand.

**Memory.** No heap allocation after setup, no `std::vector` or `std::string` where a fixed size or
`StringRef` fits. On ESP8266 `.rodata` is RAM: const tables and strings go in PROGMEM. For any change
that adds data or code, ask for v25iboard `.rodata` and `.data` (and v32board flash) compared with `main`.

**Platforms** ([AGENTS.md](../../../AGENTS.md#framework-esp-idf-vs-arduino)). ESP32 builds are ESP-IDF
only: flag any Arduino API on an ESP32 path. ESP8266 builds are Arduino. UART, RMT and interrupt changes
must build on both.

**Door logic needs tests** ([AGENTS.md](../../../AGENTS.md#tests)). A behaviour change in
`door_control*`, `secplus1_door*`, `secplus2_door*` or `dry_contact_door*` needs a test in
`tests/door_control/`. Encoder and timing tests model a soft-stop door (step gaps grow near each limit,
for example 150 ms steps ending with 300, 500, 800, 1300, 2000 and 2600 ms), not a constant-speed one.
Do not accept "door speed is constant" as a reason to dismiss an encoder edge case.

**The known_bug workflow.** A case `main` gets wrong is first added as a test of the wanted behaviour,
marked `@known_bug(...)`, in a tests-only PR. The fix PR removes only the markers of the tests it makes
pass, after merging `main`, so a newer tests PR cannot break the import. Flag a fix PR that edits the
expectations of an existing test instead of removing its marker.

**No branching in tests.** A test with an `if` or a loop over different paths gets split into one test
per path.

**Keep race guards.** Retries, confirmations, debounces and one-command-at-a-time guards are there
because a real opener needed them. Do not suggest removing them as simplification, and flag a PR that
removes one without saying why it is safe.

**Door commands.** The last door command wins: a new press always replaces an unsent one, with no
exceptions and no replay of earlier presses. MOTOR_ON is optional; some Security+ 2.0 openers never send
it, so no logic may depend on it, and tests must cover the path without it.

**Security+ 2.0 queue.** A line that stays busy for 10 s flushes the whole queue. There is no
per-command age-out; do not ask for one. Findings that need a queue 14 or more deep are not real cases.

**Python codegen.** `esphome config <board>.yaml` must pass for every board YAML the change can affect,
not just one. A new top-level YAML is also mirrored in `static/` and added to the `firmware` matrix in
`.github/workflows/build.yml` ([AGENTS.md](../../../AGENTS.md#web-installer-and-static)).

**PR text** ([AGENTS.md](../../../AGENTS.md#pull-request-rules)). The What / Why / How / Testing body, no
em-dashes or sentence-separating dashes, one plain disclosure line at the end, no AI trailers or emoji,
agent output only in a collapsed `<details>` footer. A behaviour change stays in draft until it has been
tested on a real board; check the Testing section names the board, protocol and head, and point to the
[`hardware-test`](../hardware-test/SKILL.md) skill when it does not.

## Reporting

List blocking findings first, each with the file and line, what goes wrong on a real door or board, and
the smallest fix. Then the non-blocking and pre-existing ones. Say plainly when there is nothing to block.
