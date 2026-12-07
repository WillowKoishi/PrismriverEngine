#!/usr/bin/env bash
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
JAR_PATH="$SCRIPT_DIR/prismriver-studio/build/libs/prismriver-studio-0.2.0-SNAPSHOT.jar"
if [[ ! -f "$JAR_PATH" ]]; then
  echo "[ERROR] Studio JAR not found at $JAR_PATH"
  echo "Run 'gradle build' first."
  exit 1
fi
exec java -Xdock:name="PrismriverEngine Studio" -jar "$JAR_PATH"
