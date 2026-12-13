set -eu
cd "$(dirname "$0")"
flags=""
if [ "${M4_COUNT_OPS:-0}" = 1 ]; then flags="-DM4_COUNT_OPS"; fi
if [ -n "${PYBIND11_INCLUDE:-}" ]; then
    includes="$(python3-config --includes) -I${PYBIND11_INCLUDE}"
else
    includes="$(python3 -m pybind11 --includes)"
fi
${CXX:-c++} -std=c++17 -O2 -Wall -Wextra -Werror -fPIC -shared -fvisibility=hidden $flags $includes integration/native.cpp -o integration/_native.so
