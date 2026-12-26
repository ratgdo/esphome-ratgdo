#!/usr/bin/env python3
"""Ask whether quiet issues still happen, then warn, then close them.

Each step needs the one before it to have gone unanswered:

1. No comment for 180 days: ask if the problem still happens, and on which
   version and board.
2. No answer for 30 days: say that the issue will be closed in 30 days.
3. No answer for 30 more days: close it as not planned.

A comment from anyone but a bot, reopening the issue or asking for logs with the
missing-logs label starts over at step 1. The issue's updated_at is not used:
every label or type change moves it.
"""

import argparse
from datetime import UTC, datetime, timedelta
import json
import os
import subprocess
import sys
import time
from typing import Any

BOT_LOGIN = "github-actions[bot]"
QUIET = timedelta(days=180)
ANSWER = timedelta(days=30)
# Spreads the first pass over the old issues across several days.
MAX_ACTIONS = 10

SKIP_TYPES = {"Feature", "Task"}
SKIP_LABELS = {"documentation", "enhancement", "help wanted", "keep-open"}
# missing-logs.yml asks the reporter for logs when this label is added.
LOGS_LABEL = "missing-logs"
SKIP_AUTHORS = {"COLLABORATOR", "MEMBER", "OWNER"}

ASK = "ask"
WARN = "warn"
CLOSE = "close"

MESSAGES = {
    ASK: """\
There has been no activity here for six months. Does this problem still happen \
with the [newest firmware](https://ratgdo.github.io/esphome-ratgdo/)?

Please reply with:

- whether it still happens
- the ratgdo release version or commit SHA
- the ESPHome release version or commit SHA
- the ratgdo board (for example v2.5i, v3.2 / ratgdo32 or ratgdo32 disco)

If it is fixed, please say so or close the issue.""",
    WARN: """\
There has been no answer for a month, so this issue will be closed in another \
month, after {close_date}.

To keep it open, please reply with whether the problem still happens, the \
ratgdo and ESPHome release versions or commit SHAs, and the ratgdo board.""",
    CLOSE: """\
Closing this because nobody has confirmed that it still happens.

If it does, please comment with the ratgdo and ESPHome release versions or \
commit SHAs and the ratgdo board, and it can be reopened.""",
}


def marker(step: str) -> str:
    """Return the hidden text that identifies a step's comment."""
    return f"<!-- reconfirm-issues: {step} -->"


def gh(*args: str, payload: dict[str, Any] | None = None) -> Any:
    """Call the GitHub API and return the decoded answer."""
    command = ["gh", "api", *args]
    if payload is not None:
        command += ["--input", "-"]
    result = subprocess.run(
        command,
        check=True,
        stdout=subprocess.PIPE,
        text=True,
        input=None if payload is None else json.dumps(payload),
    )
    return json.loads(result.stdout)


def gh_all(path: str) -> list[dict[str, Any]]:
    """Return the items of every page of a GitHub list."""
    pages = gh("--paginate", "--slurp", path)
    return [item for page in pages for item in page]


def is_candidate(issue: dict[str, Any]) -> bool:
    """Return whether the issue is a problem report from a user."""
    return (
        "pull_request" not in issue
        and not issue["locked"]
        and (issue.get("type") or {}).get("name") not in SKIP_TYPES
        and issue["author_association"] not in SKIP_AUTHORS
        and SKIP_LABELS.isdisjoint(label["name"] for label in issue["labels"])
    )


def last_step(
    created_at: str, timeline: list[dict[str, Any]]
) -> tuple[str | None, datetime]:
    """Return the last unanswered step and when it, or the last activity, was."""
    step = None
    since = datetime.fromisoformat(created_at)
    for event in timeline:
        if event["event"] == "reopened" or (
            event["event"] == "labeled" and event["label"]["name"] == LOGS_LABEL
        ):
            step = None
        elif event["event"] == "commented":
            user = event.get("user") or {}
            if user.get("type") != "Bot":
                step = None
            elif user["login"] == BOT_LOGIN:
                body = event.get("body") or ""
                found = next((s for s in MESSAGES if marker(s) in body), None)
                if found is None:
                    continue
                step = found
            else:
                continue
        else:
            continue
        since = datetime.fromisoformat(event["created_at"])
    return step, since


def next_step(step: str | None, since: datetime, now: datetime) -> str | None:
    """Return the step that is due now, if any."""
    waited = now - since
    if step is None:
        return ASK if waited >= QUIET else None
    if step == ASK:
        return WARN if waited >= ANSWER else None
    if step == WARN:
        return CLOSE if waited >= ANSWER else None
    # The closing comment was posted but closing failed.
    return CLOSE


def apply_step(
    repo: str, number: int, step: str, previous: str | None, now: datetime
) -> None:
    """Post the step's comment, and close the issue on the last step."""
    path = f"repos/{repo}/issues/{number}"
    if step != previous:
        close_date = f"{now + ANSWER:%B} {(now + ANSWER).day}, {(now + ANSWER).year}"
        body = MESSAGES[step].format(close_date=close_date)
        gh(f"{path}/comments", payload={"body": f"{body}\n\n{marker(step)}"})
    if step == CLOSE:
        gh(
            "--method",
            "PATCH",
            path,
            payload={"state": "closed", "state_reason": "not_planned"},
        )


def run(repo: str, now: datetime, *, dry_run: bool, limit: int, per_page: int) -> int:
    """Take the due step on up to limit issues, oldest first."""
    failed = False
    taken = 0
    issues = gh_all(
        f"repos/{repo}/issues?state=open&sort=created&direction=asc&per_page={per_page}"
    )
    candidates = [issue for issue in issues if is_candidate(issue)]
    print(f"{len(issues)} open issues and PRs, {len(candidates)} to check")
    for issue in candidates:
        number = issue["number"]
        if now - datetime.fromisoformat(issue["created_at"]) < QUIET:
            continue
        if taken == limit:
            print(f"Stopping at {limit} issues, the rest wait for the next run")
            break
        try:
            timeline = gh_all(
                f"repos/{repo}/issues/{number}/timeline?per_page={per_page}"
            )
            previous, since = last_step(issue["created_at"], timeline)
            step = next_step(previous, since, now)
            if step is None:
                continue
            if not dry_run:
                # It may have been labeled or closed since the list was read.
                current = gh(f"repos/{repo}/issues/{number}")
                if current["state"] != "open" or not is_candidate(current):
                    continue
            taken += 1
            print(f"#{number}: {step} (waiting since {since:%Y-%m-%d})")
            if not dry_run:
                apply_step(repo, number, step, previous, now)
                time.sleep(1)
        except subprocess.CalledProcessError as err:
            print(f"#{number}: {err}", file=sys.stderr)
            failed = True
    print(f"{taken} issues {'due' if dry_run else 'handled'}")
    return 1 if failed else 0


def main(argv: list[str] | None = None) -> int:
    """Parse the arguments and run."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--repo", default=os.environ.get("GITHUB_REPOSITORY"))
    parser.add_argument("--dry-run", action="store_true", help="only print the steps")
    parser.add_argument("--limit", type=int, default=MAX_ACTIONS)
    parser.add_argument("--per-page", type=int, default=100)
    args = parser.parse_args(argv)
    if not args.repo:
        parser.error("--repo or GITHUB_REPOSITORY is required")
    return run(
        args.repo,
        datetime.now(UTC),
        dry_run=args.dry_run,
        limit=args.limit,
        per_page=args.per_page,
    )


if __name__ == "__main__":
    sys.exit(main())
