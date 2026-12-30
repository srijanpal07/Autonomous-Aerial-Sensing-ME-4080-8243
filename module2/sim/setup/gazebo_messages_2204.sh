#!/usr/bin/env bash
# Ubuntu 22.04 only: Gazebo's Python messages for our scripts. install_all.sh runs this.
#
# On 22.04 the package python3-gz-msgs10 was made with an old protobuf (3.12). The drone library mavsdk needs a new
# one, and the two do not work together ("Descriptors cannot be created directly"). So the message files are made
# again from Gazebo's own definitions, with a tool that fits, and put into .venv, where Python finds them first.
set -euo pipefail

SIM="$(cd "$(dirname "$0")/.." && pwd)"
PY="$SIM/.venv/bin/python"
FROM=/usr/share/gz/gz-msgs10/protos
OLD=/usr/lib/python3/dist-packages/gz/msgs10
SITE=$("$PY" -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')
tmp=$(mktemp -d); trap 'rm -rf "$tmp"' EXIT

grpc=$("$PY" -c 'from importlib.metadata import version; print(version("grpcio"))')
"$PY" -m pip install --quiet --target "$tmp/tool" "grpcio-tools==$grpc"       # the tool that fits the installed protobuf
mkdir "$tmp/new"
PYTHONPATH="$tmp/tool" "$PY" -m grpc_tools.protoc -I "$FROM" --python_out="$tmp/new" "$FROM"/gz/msgs/*.proto
cp "$OLD/__init__.py" "$tmp/new/gz/msgs/"                                     # makes the names gz.msgs and gz.msgs10 the same
rm -rf "$SITE/gz/msgs10"; mkdir -p "$SITE/gz"
cp -r "$tmp/new/gz/msgs" "$SITE/gz/msgs10"
"$PY" -c 'import mavsdk_grpc
from gz.msgs10.param_pb2 import Param
from gz.transport13 import Node
p = Param(); p.params["x"].double_value = 1; assert dict(p.params.items())
print("Gazebo messages for Python: ok")'
