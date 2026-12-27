"""Test that .github/workflows/cancel-closed-pr.yml reaches the runs of every other workflow."""

from pathlib import Path

import yaml

WORKFLOWS = Path(__file__).parents[2] / ".github" / "workflows"
# What GitHub puts in for pull request 7
VALUES = {
    "${{ github.ref }}": "refs/pull/7/merge",
    "${{ github.event.pull_request.number || github.sha }}": "7",
    "${{ github.event.number }}": "7",
}


def group_of_pull_7(group: str) -> str:
    """Return the concurrency group of pull request 7."""
    for expression, value in VALUES.items():
        group = group.replace(expression, value)
    return group


def test_the_groups_of_every_workflow_a_pull_request_runs() -> None:
    workflows = {p.name: yaml.safe_load(p.read_text()) for p in WORKFLOWS.glob("*.yml")}
    cancel = workflows.pop("cancel-closed-pr.yml")
    del workflows["pr-event.yml"]  # over in seconds, and has no group
    running = {
        group_of_pull_7(workflow["concurrency"]["group"])
        for workflow in workflows.values()
        # YAML 1.1 reads the key "on" as True
        if "pull_request" in workflow[True]
    }
    groups = cancel["jobs"]["cancel"]["strategy"]["matrix"]["group"]
    assert {group_of_pull_7(group) for group in groups} == running
