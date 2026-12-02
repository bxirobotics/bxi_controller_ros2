# Source in the shell that will launch the controller.
if [[ ${BASH_SOURCE[0]} == "$0" || $# != 1 || $1 != /* ]]; then
    echo 'Usage: source /path/to/elf3_perf/arm.sh /absolute/new/run-directory' >&2
    return 2 2>/dev/null || exit 2
fi
if [[ -e $1/run.json ]]; then
    echo "This run directory already has a capture: $1" >&2
    return 1
fi
mkdir -p -- "$1" || return 1
export ELF3_PERF_RUN="$1"
elf3_hook_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/hook" && pwd -P) || return 1
export PYTHONPATH="$elf3_hook_dir${PYTHONPATH:+:$PYTHONPATH}"
unset elf3_hook_dir
echo "Example timing armed for $ELF3_PERF_RUN; launch the controller normally in this shell."

