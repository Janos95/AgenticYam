#!/bin/sh
# Connect a model to the supervisor's existing workspace. Never arm hardware here.
set -eu
repo=$(cd "$(dirname "$0")/.." && pwd)
workspace=$(cd "${1:?Pass the live workspace path and task}" && pwd)
task=${2:?Pass the task as the second argument}
model=${3:-${YAM_MODEL:-gpt-6.3-astra}}
test -f "$workspace/ready" || { echo 'No running operator session' >&2; exit 1; }
cd "$workspace"
python=$repo/.venv/bin/python

# The tool call stays open while the arm is stopped at the panel, so allow an hour.
claude_cli() {
    unset CLAUDECODE
    MCP_TOOL_TIMEOUT=3600000 claude -p --model "$model" --effort medium --tools "" \
        --allowedTools mcp__yam__step --no-session-persistence --setting-sources "" --strict-mcp-config \
        --mcp-config "{\"mcpServers\":{\"yam\":{\"command\":\"$python\",\"args\":[\"-I\",\"$repo/tools/act.py\"]}}}"
}
codex_cli() {
    codex exec --ephemeral --strict-config -C "$workspace" -s read-only \
        -m "$model" -c 'model_reasoning_effort="medium"' \
        -c 'service_tier="priority"' --disable memories --color never \
        -c "mcp_servers.yam={command='$python',args=['-I','$repo/tools/act.py'],cwd='$workspace',required=true,tool_timeout_sec=3600,tools.step.approval_mode='approve'}" -
}
case $model in
    claude*) run=claude_cli ;;
    *) run=codex_cli ;;
esac
# The [phone] line only applies when there is a second camera.
if test -f "$workspace/scene.jpg"; then phone='s/^\[phone\] //'; else phone='/^\[phone\]/,/^$/d'; fi
sed "$phone" "$repo/plans/operator.txt" |
    "$python" -I -c 'import sys; print(sys.stdin.read().replace("{task}", sys.argv[1]), end="")' "$task" | $run
