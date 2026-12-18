#!/bin/sh
# Only connect to the supervisor's existing workspace. Never arm hardware here.
set -eu
repo=$(cd "$(dirname "$0")/.." && pwd)
workspace=$(cd "${1:?Pass the live workspace path and task}" && pwd)
task=${2:?Pass the task as the second argument}
test -f "$workspace/ready" || { echo 'No running operator session' >&2; exit 1; }
{
    cat "$repo/plans/operator.txt"
    printf '\n%s\n' "$task"
} | codex exec --ephemeral --strict-config -C "$workspace" -s read-only \
    -m "${YAM_MODEL:-gpt-6.3-astra}" -c 'model_reasoning_effort="medium"' \
    -c 'service_tier="priority"' --disable memories --color never \
    -c "mcp_servers.yam={command='$repo/.venv/bin/python',args=['-I','$repo/tools/act.py'],cwd='$workspace',required=true,tool_timeout_sec=80,tools.step.approval_mode='approve'}" -
