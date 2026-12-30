#!/usr/bin/env bash
# Assemble the public course website into _site/ (repo root).
# Used by .github/workflows/pages.yml and for local preview:
#   bash site/build.sh && python3 -m http.server 8000 --directory _site
#
# Only what is listed here is published. The rest of the repo (answer keys,
# slides, workbooks, notes) stays private. Add new public files deliberately.
set -euo pipefail

root="$(cd "$(dirname "$0")/.." && pwd)"
out="$root/_site"

rm -rf "$out"
mkdir -p "$out"

# Site pages and assets
cp -r "$root/site/." "$out/"
rm -f "$out/README.md" "$out/build.sh"

# Browser tools (explicit list)
for tool in cascade-pid-bench hover-endurance-calculator; do
  mkdir -p "$out/tools/$tool"
  cp "$root/tools/$tool/index.html" "$out/tools/$tool/index.html"
done

# Serve files as-is (no Jekyll processing on GitHub Pages)
touch "$out/.nojekyll"

# Guard: never publish Office files or anything named like an answer key or solution
bad="$(find "$out" -type f \( -iname '*.docx' -o -iname '*.pptx' -o -iname '*.xlsx' -o -iname '*answer*' -o -iname '*solution*' \) -print)"
if [ -n "$bad" ]; then
  echo "Refusing to publish these files:" >&2
  echo "$bad" >&2
  exit 1
fi

echo "Built $(find "$out" -type f | wc -l) files into $out"
